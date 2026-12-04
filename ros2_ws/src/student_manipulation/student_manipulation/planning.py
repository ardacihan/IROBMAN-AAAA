"""Motion planning layer.

Grasps are reported feasible only after the collision-sensitive descent works:

1. filter candidates with IK (collision-aware at the pre-pose),
2. rank the survivors by joint travel,
3. probe the approach with a short time budget,
4. prove the straight Cartesian descent with collision checking enabled.

The MoveIt planning-scene mirror and attach/detach state live in ``scene.py``.
"""
import time
from copy import deepcopy
from threading import Event, Lock, Thread

import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Pose, PoseStamped, Quaternion, Vector3
from moveit_msgs.msg import (Constraints, JointConstraint,
                             MoveItErrorCodes, OrientationConstraint,
                             PositionConstraint, RobotState, RobotTrajectory)
from moveit_msgs.srv import GetCartesianPath, GetMotionPlan, GetPositionIK
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from student_manipulation_msgs.msg import ObjectArray
from student_manipulation_msgs.srv import (PlanDropObject, PlanGraspObject,
                                            PlanMoveToPose,
                                            SetObjectAttachment)
from trajectory_msgs.msg import JointTrajectoryPoint

from .scene import SceneManager
from .types import (OBJECT_TOPIC, PLACE_CLEARANCE_M, PLACE_TCP_OFFSET_M,
                    ROBOT_ATTACH_LINK, ROBOT_GROUP_NAME, ROBOT_TCP_LINK,
                    ROBOT_TCP_OFFSET_FROM_HAND_M, Grasp, ObjectEstimate,
                    ObjectType, Place, PlanResult)
from .util import (_blank_plan, _configure_motion, _end_state,
                   _face_orientations, _grasp_from_msg, _joint_distance,
                   _joints, _offset_pose, _optional, _pre_pose,
                   _request_start_state, _seed_state, _set_if_present,
                   _wrist_order)

VELOCITY_SCALING = 0.8
ACCELERATION_SCALING = 0.8
PLAN_ATTEMPTS = 10
PLAN_TIME_S = 5.0
PROBE_ATTEMPTS = 1
PROBE_TIME_S = 0.5

POSITION_TOLERANCE_M = 0.005
ORIENTATION_TOLERANCE_RAD = 0.1
JOINT_TOLERANCE_RAD = 0.01
CARTESIAN_MAX_STEP_M = 0.01
CARTESIAN_JUMP_THRESHOLD = 0.0
CARTESIAN_MIN_FRACTION = 0.999


def _pose_constraints(goal: PoseStamped) -> Constraints:
    """TCP position + orientation goal for MoveIt."""
    position = PositionConstraint()
    position.header = goal.header
    position.link_name = ROBOT_TCP_LINK
    position.constraint_region.primitives = [
        SolidPrimitive(type=SolidPrimitive.SPHERE,
                       dimensions=[POSITION_TOLERANCE_M])]
    region_pose = Pose()
    region_pose.position = goal.pose.position
    region_pose.orientation.w = 1.0
    position.constraint_region.primitive_poses = [region_pose]
    position.weight = 1.0

    orientation = OrientationConstraint()
    orientation.header = goal.header
    orientation.link_name = ROBOT_TCP_LINK
    orientation.orientation = goal.pose.orientation
    orientation.absolute_x_axis_tolerance = ORIENTATION_TOLERANCE_RAD
    orientation.absolute_y_axis_tolerance = ORIENTATION_TOLERANCE_RAD
    orientation.absolute_z_axis_tolerance = ORIENTATION_TOLERANCE_RAD
    orientation.weight = 1.0

    return Constraints(position_constraints=[position],
                       orientation_constraints=[orientation])


def _joint_constraints(goal: RobotState) -> Constraints:
    """Exact arm-configuration goal for MoveIt."""
    constraints = []
    for name, position in _joints(goal).items():
        joint = JointConstraint()
        joint.joint_name = name
        joint.position = position
        joint.tolerance_above = JOINT_TOLERANCE_RAD
        joint.tolerance_below = JOINT_TOLERANCE_RAD
        joint.weight = 1.0
        constraints.append(joint)
    return Constraints(joint_constraints=constraints)


def _lifted_pose(source: PoseStamped, orientation: Quaternion,
                 z_offset_m: float) -> PoseStamped:
    """Copy of ``source`` lifted along world z with a new orientation."""
    pose = _offset_pose(source, Vector3(z=1.0), z_offset_m)
    pose.pose.orientation = orientation
    return pose


def _down() -> Vector3:
    """Top-down approach direction."""
    return Vector3(x=0.0, y=0.0, z=-1.0)


def _reverse_trajectory(trajectory: RobotTrajectory) -> RobotTrajectory:
    """Reverse a trajectory so it retraces the same joint path."""
    reversed_trajectory = deepcopy(trajectory)
    points = reversed_trajectory.joint_trajectory.points
    if not points:
        return reversed_trajectory
    times = [point.time_from_start.sec + point.time_from_start.nanosec * 1e-9
             for point in points]
    total = times[-1]
    reversed_points = []
    for point, time in zip(reversed(points), reversed(times)):
        reversed_point = JointTrajectoryPoint()
        reversed_point.positions = list(point.positions)
        reversed_point.velocities = [-value for value in point.velocities]
        reversed_point.accelerations = [-value
                                        for value in point.accelerations]
        remaining = total - time
        reversed_point.time_from_start.sec = int(remaining)
        reversed_point.time_from_start.nanosec = int(
            (remaining - int(remaining)) * 1e9)
        reversed_points.append(reversed_point)
    for point in (reversed_points[0], reversed_points[-1]):
        point.velocities = [0.0] * len(point.positions)
        point.accelerations = [0.0] * len(point.positions)
    reversed_trajectory.joint_trajectory.points = reversed_points
    return reversed_trajectory


class MotionPlanner(Node):
    """Keeps the MoveIt world in sync and serves the planning services."""

    def __init__(self):
        super().__init__('motion_planner')

        self._client_lock = Lock()
        self._joint_positions: dict[str, float] = {}

        # Motion scaling parameters (overridable via ROS2 params)
        self.declare_parameter('vel_scaling', float(VELOCITY_SCALING))
        self._vel_scaling = self.get_parameter('vel_scaling').value

        self.declare_parameter('acc_scaling', float(ACCELERATION_SCALING))
        self._acc_scaling = self.get_parameter('acc_scaling').value

        # Blocking MoveIt calls need a node that keeps spinning while this
        # node's service callbacks wait for their responses.
        self._client_node = Node('motion_planner_clients')
        self._client_executor = SingleThreadedExecutor()
        self._client_executor.add_node(self._client_node)
        self._client_thread = Thread(target=self._spin_clients, daemon=True)
        self._client_thread.start()

        self.scene = SceneManager(self.get_logger(), self._client_node,
                                  self._client_lock)
        self._plan_client = self._client_node.create_client(
            GetMotionPlan, '/plan_kinematic_path')
        self._cartesian_client = self._client_node.create_client(
            GetCartesianPath, '/compute_cartesian_path')
        self._ik_client = self._client_node.create_client(
            GetPositionIK, '/compute_ik')
        self._client_node.create_subscription(
            JointState, '/joint_states', self._on_joint_state,
            qos_profile_sensor_data)

        scene_group = MutuallyExclusiveCallbackGroup()
        plan_group = MutuallyExclusiveCallbackGroup()
        attach_group = MutuallyExclusiveCallbackGroup()
        self.create_subscription(ObjectArray, OBJECT_TOPIC,
                                 self.scene.sync, 10,
                                 callback_group=scene_group)
        self.create_service(PlanGraspObject, '/plan_grasp_object',
                            self._srv_plan_grasp_object,
                            callback_group=plan_group)
        self.create_service(PlanDropObject, '/plan_drop_object',
                            self._srv_plan_drop_object,
                            callback_group=plan_group)
        self.create_service(PlanMoveToPose, '/plan_move_to_pose',
                            self._srv_plan_move_to_pose,
                            callback_group=plan_group)
        self.create_service(SetObjectAttachment, '/set_object_attachment',
                            self._srv_set_object_attachment,
                            callback_group=attach_group)

    # --- lifecycle ----------------------------------------------------------

    def _spin_clients(self) -> None:
        """Spin the MoveIt client node until the context shuts down."""
        try:
            self._client_executor.spin()
        except ExternalShutdownException:
            pass

    def destroy_node(self) -> None:
        """Stop the background client executor before destroying the node."""
        self._client_executor.shutdown(timeout_sec=1.0)
        self._client_thread.join(timeout=1.0)
        if rclpy.ok():
            self._client_node.destroy_node()
        super().destroy_node()

    def _on_joint_state(self, message: JointState) -> None:
        self._joint_positions = dict(zip(message.name, message.position))

    # --- MoveIt service plumbing -------------------------------------------

    def _call(self, client, request, timeout_s: float):
        """Call a service with a timeout; None on timeout or failure."""
        if not client.service_is_ready():
            return None
        future = client.call_async(request)
        done = Event()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout_s):
            future.cancel()
            return None
        if future.exception() is not None:
            self.get_logger().error(f'service call failed: {future.exception()}')
            return None
        return future.result()

    def _call_locked(self, client, request, timeout_s: float):
        """Serialize with scene updates and wait for a pending sync first."""
        with self._client_lock:
            self.scene.wait_for_sync()
            return self._call(client, request, timeout_s)

    # --- planning scene (state and client live in scene.py) ----------------

    def _attach(self, object_id: str,
                link_name: str = ROBOT_ATTACH_LINK) -> tuple[bool, str]:
        """Attach an object to the robot."""
        return self.scene.attach(object_id, link_name)

    def _detach(self, object_id: str, world_pose: PoseStamped | None = None,
                link_name: str = ROBOT_ATTACH_LINK) -> tuple[bool, str]:
        """Detach an object back into the world."""
        return self.scene.detach(object_id, world_pose, link_name)

    # --- motion primitives (MoveIt requests) -------------------------------

    def _motion_request(self, constraints: Constraints,
                        start_state: RobotState | None,
                        probe: bool) -> GetMotionPlan.Request:
        request = GetMotionPlan.Request()
        motion_plan_request = request.motion_plan_request
        motion_plan_request.group_name = ROBOT_GROUP_NAME
        motion_plan_request.num_planning_attempts = (
            PROBE_ATTEMPTS if probe else PLAN_ATTEMPTS)
        motion_plan_request.allowed_planning_time = (
            PROBE_TIME_S if probe else PLAN_TIME_S)
        _configure_motion(motion_plan_request, start_state,
                          self._vel_scaling, self._acc_scaling)
        motion_plan_request.goal_constraints = [constraints]
        return request

    def _solve(self, request: GetMotionPlan.Request) -> PlanResult:
        response = self._call_locked(self._plan_client, request, 15.0)
        if response is None:
            return PlanResult(
                False, reason='planning service unavailable or timed out')
        plan_response = response.motion_plan_response
        if plan_response.error_code.val != MoveItErrorCodes.SUCCESS:
            return PlanResult(
                False, error_code=plan_response.error_code.val,
                reason=f'planning failed with error code '
                       f'{plan_response.error_code.val}')
        return PlanResult(True, trajectory=plan_response.trajectory)

    def _plan(self, goal: PoseStamped, start_state: RobotState | None = None,
              probe: bool = False) -> PlanResult:
        """Plan in joint space to a TCP pose; returns MoveIt's timed trajectory."""
        return self._solve(
            self._motion_request(_pose_constraints(goal), start_state, probe))

    def _plan_to_joints(self, goal: RobotState,
                        start_state: RobotState | None = None,
                        probe: bool = False) -> PlanResult:
        """Plan to an exact arm configuration (an IK solution).

        Fixes the IK branch at the pre-pose, so the straight descent that
        follows starts on the same branch the grasp IK was solved on.
        """
        return self._solve(
            self._motion_request(_joint_constraints(goal), start_state, probe))

    def _plan_line(self, goal: PoseStamped,
                   start_state: RobotState | None = None,
                   allow_joint_fallback: bool = True) -> PlanResult:
        """Straight-line move, optionally falling back to joint-space planning.

        KDL can lose the IK branch part-way through a long Cartesian descent;
        joint-space planning still reaches the same pose from another branch.
        Contact-phase checks pass ``allow_joint_fallback=False``: a joint-space
        swing next to a tower is not a descent.
        """
        request = GetCartesianPath.Request()
        request.header = goal.header
        request.group_name = ROBOT_GROUP_NAME
        request.link_name = ROBOT_TCP_LINK
        request.waypoints = [goal.pose]
        request.max_step = CARTESIAN_MAX_STEP_M
        request.jump_threshold = CARTESIAN_JUMP_THRESHOLD
        request.avoid_collisions = True
        _configure_motion(request, start_state,
                          self._vel_scaling, self._acc_scaling)

        response = self._call_locked(self._cartesian_client, request, 15.0)
        if response is None:
            cartesian = PlanResult(
                False, reason='cartesian service unavailable or timed out')
        elif response.fraction >= CARTESIAN_MIN_FRACTION:
            return PlanResult(True, trajectory=response.solution)
        else:
            cartesian = PlanResult(
                False, error_code=response.error_code.val,
                reason=f'cartesian path covered {response.fraction:.1%}')
        if not allow_joint_fallback:
            return cartesian
        joint = self._plan(goal, start_state)
        return joint if joint.ok else cartesian

    def _ik(self, pose: PoseStamped, seed: RobotState | None,
            avoid_collisions: bool) -> RobotState | None:
        """One IK solution for the TCP pose, seeded from ``seed``."""
        request = GetPositionIK.Request()
        ik_request = request.ik_request
        ik_request.group_name = ROBOT_GROUP_NAME
        ik_request.ik_link_name = ROBOT_TCP_LINK
        ik_request.pose_stamped = pose
        ik_request.avoid_collisions = avoid_collisions
        ik_request.timeout = Duration(sec=0, nanosec=int(0.05 * 1e9))
        ik_request.robot_state = _seed_state(seed)
        response = self._call_locked(self._ik_client, request, 2.0)
        if (response is None
                or response.error_code.val != MoveItErrorCodes.SUCCESS):
            return None
        return response.solution

    # --- candidates, IK ranking, and feasibility ----------------------------

    def _rank_targets(self, targets: list[Grasp | Place],
                      start_state: RobotState | None):
        """Drop targets without IK, order the rest by joint travel.

        Returns ``(ranked, failed)``: ``ranked`` holds ``(target, pre_pose_ik)``
        pairs, cheapest first. If the IK service is down every target is kept
        in its given order with ``None`` and planning uses pose goals.
        """
        if not self._ik_client.service_is_ready():
            return [(target, None) for target in targets], []
        reference = (_joints(start_state) if start_state is not None
                     else self._joint_positions)
        scored, failed = [], []
        for target in targets:
            pre_ik = self._ik(_pre_pose(target), start_state,
                              avoid_collisions=True)
            tcp_ik = (self._ik(target.tcp_pose, pre_ik, avoid_collisions=False)
                      if pre_ik is not None else None)
            if pre_ik is None or tcp_ik is None:
                failed.append(target)
                continue
            pre_joints = _joints(pre_ik)
            cost = (_joint_distance(reference, pre_joints)
                    + _joint_distance(pre_joints, _joints(tcp_ik)))
            scored.append((cost, target, pre_ik))
        scored.sort(key=lambda item: item[0])  # stable: ties keep candidate order
        return [(target, pre_ik) for _, target, pre_ik in scored], failed

    def _plan_with_descent(self, target: Grasp | Place,
                           pre_ik: RobotState | None,
                           start_state: RobotState | None):
        """Plan the approach and prove the straight descent works.

        Returns ``(approach, descend, reason)``; ``reason`` is empty on success.
        """
        approach = self.plan_approach(target, start_state,
                                      joint_goal=pre_ik, probe=True)
        if not approach.ok:
            return approach, None, f'approach: {approach.reason}'
        descend = self._plan_line(target.tcp_pose,
                                  _end_state(approach.trajectory),
                                  allow_joint_fallback=False)
        if not descend.ok:
            return approach, descend, f'descent: {descend.reason}'
        return approach, descend, ''

    def _plan_grasp_candidates(self, ranked, start_state,
                               limit: int) -> tuple[list, int, str]:
        """Plan up to ``limit`` ranked grasps; blank plans for the rest.

        Returns ``(plans, feasible_count, reason)``.
        """
        plans, feasible = [], 0
        reason = 'no grasp candidate has an IK solution'
        for grasp, pre_ik in ranked:
            plan = _blank_plan(grasp)
            plans.append(plan)
            if feasible >= limit:
                continue  # enough planned; the rest stay unplanned
            approach, descend, failure = self._plan_with_descent(
                grasp, pre_ik, start_state)
            if failure:
                reason = failure
                continue
            plan.feasible = True
            plan.approach_trajectory = approach.trajectory
            _set_if_present(plan, 'descend_trajectory', descend.trajectory)
            _set_if_present(plan, 'retreat_trajectory',
                            _reverse_trajectory(descend.trajectory))
            feasible += 1
        return plans, feasible, reason

    def _first_planned(self, ranked, start_state):
        """Return the first ranked target whose approach and descent both work.

        Returns ``(target, approach, descend, reason)``; ``target`` is ``None``
        when every candidate failed and ``reason`` explains the last failure.
        """
        reason = 'no candidate has an IK solution'
        for target, pre_ik in ranked:
            approach, descend, failure = self._plan_with_descent(
                target, pre_ik, start_state)
            if not failure:
                return target, approach, descend, ''
            reason = failure
        return None, None, None, reason

    def plan_grasp_object(self, obj: ObjectEstimate) -> list[Grasp]:
        """Four top grasps for a cube, one per face, fingers face-aligned."""
        if obj.kind != ObjectType.CUBE:
            return []
        return [
            Grasp(object_id=obj.id,
                  tcp_pose=_lifted_pose(obj.pose, orientation,
                                        ROBOT_TCP_OFFSET_FROM_HAND_M),
                  approach=_down())
            for orientation in _face_orientations(obj.pose.pose.orientation)
        ]

    def plan_approach(self, target: Grasp | Place,
                      start_state: RobotState | None = None,
                      joint_goal: RobotState | None = None,
                      probe: bool = False) -> PlanResult:
        """Plan to the pre-grasp/pre-place pose; descent is separate."""
        if joint_goal is not None:
            return self._plan_to_joints(joint_goal, start_state, probe)
        return self._plan(_pre_pose(target), start_state, probe)

    def plan_retreat(self, target: Grasp | Place,
                     start_state: RobotState | None = None) -> PlanResult:
        """Plan straight back along the approach direction."""
        return self._plan_line(_pre_pose(target), start_state)

    def plan_to_pose(self, position: Vector3,
                     orientation: Quaternion | None = None,
                     cartesian: bool = False,
                     start_state: RobotState | None = None,
                     allow_joint_fallback: bool = True) -> PlanResult:
        """Plan a route to an arbitrary TCP pose in the world frame.

        ``orientation`` defaults to identity (level tool); ``cartesian`` selects
        a straight-line TCP path instead of joint-space planning.
        """
        goal = PoseStamped()
        goal.header.frame_id = 'world'
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x = position.x
        goal.pose.position.y = position.y
        goal.pose.position.z = position.z
        goal.pose.orientation = (orientation if orientation is not None
                                 else Quaternion(w=1.0))
        if cartesian:
            return self._plan_line(goal, start_state, allow_joint_fallback)
        return self._plan(goal, start_state)

    def _place_candidates(self, grasp: Grasp, slot_id: str,
                          slot_pose: PoseStamped) -> list[Place]:
        """Release poses for the four slot faces, least wrist rotation first.

        ``slot_pose`` is where the cube should end up; the cube is released
        ``PLACE_CLEARANCE_M`` above it.
        """
        places = []
        orientations = _wrist_order(
            _face_orientations(slot_pose.pose.orientation),
            grasp.tcp_pose.pose.orientation)
        for orientation in orientations:
            places.append(Place(
                object_id=grasp.object_id, slot_id=slot_id,
                tcp_pose=_lifted_pose(
                    slot_pose, orientation,
                    PLACE_TCP_OFFSET_M + PLACE_CLEARANCE_M),
                approach=_down()))
        return places

    # --- services -----------------------------------------------------------

    def _srv_plan_grasp_object(self, request, response):
        started = time.monotonic()
        kind = {
            PlanGraspObject.Request.CUBE: ObjectType.CUBE,
            PlanGraspObject.Request.DRAWER: ObjectType.DRAWER,
            PlanGraspObject.Request.TABLE: ObjectType.TABLE,
        }.get(request.kind)
        if kind is None:
            response.success = False
            response.reason = f'unknown object kind {request.kind}'
            return response
        obj = ObjectEstimate(
            id=request.object_id, label=request.label, pose=request.pose,
            size=request.size, kind=kind)
        grasps = self.plan_grasp_object(obj)
        if not grasps:
            response.success = False
            response.reason = f'cannot grasp {kind.value} objects'
            return response

        start_state = _request_start_state(request)
        limit = int(_optional(request, 'plan_limit', 0)) or len(grasps)
        ranked, failed = self._rank_targets(grasps, start_state)
        plans, feasible, reason = self._plan_grasp_candidates(
            ranked, start_state, limit)
        plans.extend(_blank_plan(grasp) for grasp in failed)

        response.plans = plans
        response.success = feasible > 0
        if not response.success:
            response.reason = reason
        self.get_logger().info(
            f'plan_grasp_object {request.object_id}: {len(ranked)} IK-ok, '
            f'{feasible} planned, {time.monotonic() - started:.2f} s'
            + ('' if response.success else f' ({reason})'))
        return response

    def _srv_plan_drop_object(self, request, response):
        started = time.monotonic()
        grasp = _grasp_from_msg(request.grasp)
        start_state = _request_start_state(request)
        places = self._place_candidates(grasp, request.slot_id,
                                        request.slot_pose)
        ranked, _ = self._rank_targets(places, start_state)
        place, approach, descend, reason = self._first_planned(
            ranked, start_state)

        if place is None:
            response.success = False
            response.reason = reason
            self.get_logger().info(
                f'plan_drop_object {request.slot_id} failed: {reason} '
                f'({time.monotonic() - started:.2f} s)')
            return response

        response.success = True
        response.pre_pose = _pre_pose(place)
        response.tcp_pose = place.tcp_pose
        response.release_opening_m = place.opening_m
        response.approach_trajectory = approach.trajectory
        _set_if_present(response, 'descend_trajectory', descend.trajectory)
        _set_if_present(response, 'retreat_trajectory',
                        _reverse_trajectory(descend.trajectory))
        self.get_logger().info(
            f'plan_drop_object {request.slot_id}: '
            f'{time.monotonic() - started:.2f} s')
        return response

    def _srv_plan_move_to_pose(self, request, response):
        started = time.monotonic()
        plan = self.plan_to_pose(
            request.position, request.orientation, request.cartesian,
            start_state=_request_start_state(request),
            allow_joint_fallback=not request.disable_joint_fallback)
        response.success = plan.ok
        response.reason = plan.reason
        if plan.ok:
            response.trajectory = plan.trajectory
        self.get_logger().info(
            f'plan_move_to_pose cartesian={request.cartesian}: '
            f'{"ok" if plan.ok else plan.reason}, '
            f'{time.monotonic() - started:.2f} s')
        return response

    def _srv_set_object_attachment(self, request, response):
        link_name = request.link_name or ROBOT_ATTACH_LINK
        if request.attach:
            ok, reason = self._attach(request.object_id, link_name)
        else:
            world_pose = (request.world_pose
                          if request.world_pose.header.frame_id else None)
            ok, reason = self._detach(request.object_id, world_pose, link_name)
        response.success = ok
        response.reason = reason
        return response


def main():
    """Spin the planner node until Ctrl-C or external shutdown."""
    rclpy.init()
    node = MotionPlanner()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
