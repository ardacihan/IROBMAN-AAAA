"""Motion planning layer: owns the MoveIt planning scene."""
import math
import time
from copy import deepcopy
from functools import partial
from threading import Event, Lock, Thread

import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Pose, PoseStamped, Quaternion, Vector3
from moveit_msgs.msg import (AttachedCollisionObject, CollisionObject,
                             Constraints, JointConstraint, MoveItErrorCodes,
                             OrientationConstraint, PlanningScene,
                             PositionConstraint, RobotState, RobotTrajectory)
from moveit_msgs.srv import (ApplyPlanningScene, GetCartesianPath,
                             GetMotionPlan, GetPositionIK)
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from student_manipulation_msgs.msg import Grasp as GraspMsg, GraspPlan
from student_manipulation_msgs.msg import ObjectArray
from student_manipulation_msgs.msg import ObjectEstimate as ObjectEstimateMsg
from student_manipulation_msgs.srv import (PlanDropObject, PlanGraspObject,
                                            PlanMoveToPose,
                                            SetObjectAttachment)

from .types import (CUBE_SIZE_M, GRASP_ORIENTATION_COUNT, GRASP_TCP_OFFSET_M,
                    MOTION_PLANNING_ACC_SCALING_FACTOR,
                    MOTION_PLANNING_ALLOWED_PLAN_TIME,
                    MOTION_PLANNING_CARTESIAN_JUMP_THRESHOLD,
                    MOTION_PLANNING_CARTESIAN_MAX_STEP_M,
                    MOTION_PLANNING_CARTESIAN_MIN_FRACTION,
                    MOTION_PLANNING_GOAL_TOLERANCE_M,
                    MOTION_PLANNING_NUM_PLAN_ATTEMPTS,
                    MOTION_PLANNING_ORIENTATION_TOLERANCE,
                    MOTION_PLANNING_VEL_SCALING_FACTOR, PLACE_CLEARANCE_M,
                    PLACE_TCP_OFFSET_M, ROBOT_ATTACH_LINK, ROBOT_GROUP_NAME,
                    ROBOT_TCP_LINK, ROBOT_TCP_OFFSET_FROM_HAND_M,
                    ROBOT_TOUCH_LINKS, SCENE_UPDATE_TIMEOUT_S, Grasp,
                    ObjectEstimate, ObjectType, Place, PlanResult)



def _quaternion_product(left: Quaternion, right: Quaternion) -> Quaternion:
    """Return the Hamilton product ``left * right``."""
    return Quaternion(
        x=left.w * right.x + left.x * right.w
          + left.y * right.z - left.z * right.y,
        y=left.w * right.y - left.x * right.z
          + left.y * right.w + left.z * right.x,
        z=left.w * right.z + left.x * right.y
          - left.y * right.x + left.z * right.w,
        w=left.w * right.w - left.x * right.x
          - left.y * right.y - left.z * right.z)


def _quaternion_dot(left: Quaternion, right: Quaternion) -> float:
    """Absolute dot product; 1.0 means the same rotation (q and -q equal)."""
    return abs(left.x * right.x + left.y * right.y
               + left.z * right.z + left.w * right.w)


def _cube_yaw(cube_orientation: Quaternion) -> float:
    """Cube yaw about world z; ignores 90-degree face-down rotations."""
    x, y, z, w = (cube_orientation.x, cube_orientation.y,
                  cube_orientation.z, cube_orientation.w)
    axes = (
        (1 - 2 * (y * y + z * z), 2 * (x * y + z * w)),
        (2 * (x * y - z * w), 1 - 2 * (x * x + z * z)),
        (2 * (x * z + y * w), 2 * (y * z - x * w)),
    )
    axis = max(axes, key=lambda item: item[0] ** 2 + item[1] ** 2)
    return math.atan2(axis[1], axis[0])


def _face_orientations(cube_orientation: Quaternion) -> list[Quaternion]:
    """Four palm-down TCP orientations, one per cube face."""
    yaw = _cube_yaw(cube_orientation)
    palm_down = Quaternion(x=1.0, y=0.0, z=0.0, w=0.0)
    orientations = []
    for quarter_turn in range(GRASP_ORIENTATION_COUNT):
        half_angle = (yaw / 2.0
                      + quarter_turn * math.pi / GRASP_ORIENTATION_COUNT)
        spin = Quaternion(x=0.0, y=0.0,
                          z=math.sin(half_angle), w=math.cos(half_angle))
        orientations.append(_quaternion_product(spin, palm_down))
    return orientations


def _wrist_order(orientations: list[Quaternion],
                 reference: Quaternion) -> list[Quaternion]:
    """Orientations sorted by smallest wrist rotation from ``reference``."""
    return sorted(orientations,
                  key=lambda q: -_quaternion_dot(q, reference))


def _moved(previous: Pose, current: Pose) -> bool:
    """True when ``current`` differs from ``previous`` beyond jitter."""
    distance = math.dist(
        (previous.position.x, previous.position.y, previous.position.z),
        (current.position.x, current.position.y, current.position.z))
    dot = min(1.0, _quaternion_dot(previous.orientation,
                                   current.orientation))
    return (distance > POSE_MOVED_POSITION_M
            or 2.0 * math.acos(dot) > POSE_MOVED_ANGLE_RAD)


def _dimensions(size: Vector3) -> list[float]:
    """Box extents from a perception size; cube size if it is missing."""
    extents = [size.x, size.y, size.z]
    return extents if min(extents) > 0.0 else [CUBE_SIZE_M] * 3


def _to_collision_object(object_id: str, pose: Pose, header,
                         dimensions: list[float]) -> CollisionObject:
    """Build a box CollisionObject from a ground-truth pose."""
    local_pose = Pose()
    local_pose.orientation.w = 1.0

    collision_object = CollisionObject()
    collision_object.header = deepcopy(header)
    if not collision_object.header.frame_id:
        collision_object.header.frame_id = PLANNING_FRAME
    collision_object.id = object_id
    collision_object.operation = CollisionObject.ADD
    collision_object.pose = deepcopy(pose)
    collision_object.primitives = [
        SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(dimensions))]
    collision_object.primitive_poses = [local_pose]
    return collision_object


def _offset_pose(pose: PoseStamped, direction: Vector3,
                 distance_m: float) -> PoseStamped:
    """Return a copy of ``pose`` moved ``distance_m`` along ``direction``."""
    offset = deepcopy(pose)
    offset.pose.position.x += direction.x * distance_m
    offset.pose.position.y += direction.y * distance_m
    offset.pose.position.z += direction.z * distance_m
    return offset


def _pre_pose(target: Grasp | Place) -> PoseStamped:
    """Return the pre-grasp/pre-place pose one offset back on the approach."""
    return _offset_pose(target.tcp_pose, target.approach, -target.pre_offset_m)


def _configure_motion(request, start_state: RobotState | None) -> None:
    """Apply the shared speed limits and optional start state to a request.

    Uses ``self._vel_scaling`` / ``self._acc_scaling`` from the node parameters.
    """
    request.max_velocity_scaling_factor = self._vel_scaling
    request.max_acceleration_scaling_factor = self._acc_scaling
    if start_state is not None:
        request.start_state = start_state


def _end_state(trajectory: RobotTrajectory) -> RobotState:
    """Diff state at the end of a trajectory.

    ``is_diff`` keeps the scene's attached objects and untouched joints;
    without it MoveIt treats the state as a full replacement and drops the
    held cube.
    """
    joint_trajectory = trajectory.joint_trajectory
    state = RobotState()
    state.is_diff = True
    state.joint_state.name = list(joint_trajectory.joint_names)
    state.joint_state.position = list(joint_trajectory.points[-1].positions)
    return state


def _seed_state(state: RobotState | None) -> RobotState:
    """IK seed as a diff on the live scene, without its own attached bodies."""
    seed = deepcopy(state) if state is not None else RobotState()
    seed.is_diff = True
    seed.attached_collision_objects = []
    return seed


def _joints(state: RobotState) -> dict[str, float]:
    """Arm joint positions contained in a RobotState."""
    return {name: position for name, position
            in zip(state.joint_state.name, state.joint_state.position)
            if name in ARM_JOINT_NAMES}


def _joint_distance(first: dict[str, float], second: dict[str, float]) -> float:
    """Summed absolute joint difference over the joints both states have."""
    return sum(abs(first[name] - second[name])
               for name in ARM_JOINT_NAMES if name in first and name in second)


def _optional(message, name: str, default):
    """Read a request field that may not exist in the current .srv."""
    return getattr(message, name, default)


def _set_if_present(message, name: str, value) -> None:
    """Fill a response field that may not exist in the current .srv/.msg."""
    if hasattr(message, name):
        setattr(message, name, value)


def _request_start_state(request) -> RobotState | None:
    """Optional start_state of a service request, as a diff; None if unset."""
    state = _optional(request, 'start_state', None)
    if state is None or not state.joint_state.name:
        return None
    state = deepcopy(state)
    state.is_diff = True
    return state


def _grasp_to_msg(grasp: Grasp) -> GraspMsg:
    """Convert an internal Grasp to its service representation."""
    message = GraspMsg()
    message.object_id = grasp.object_id
    message.tcp_pose = grasp.tcp_pose
    message.approach = grasp.approach
    message.pre_offset_m = grasp.pre_offset_m
    message.opening_m = grasp.opening_m
    message.close_opening_m = grasp.close_opening_m
    message.attach_link = grasp.attach_link
    return message


def _grasp_from_msg(message: GraspMsg) -> Grasp:
    """Convert a service Grasp back to the internal dataclass."""
    return Grasp(
        object_id=message.object_id, tcp_pose=message.tcp_pose,
        approach=message.approach, pre_offset_m=message.pre_offset_m,
        opening_m=message.opening_m,
        close_opening_m=message.close_opening_m,
        attach_link=message.attach_link)


def _blank_plan(grasp: Grasp) -> GraspPlan:
    """GraspPlan for a candidate that is not (yet) known to be feasible."""
    plan = GraspPlan()
    plan.grasp = _grasp_to_msg(grasp)
    plan.pre_pose = _pre_pose(grasp)
    plan.feasible = False
    return plan


class MotionPlanner(Node):
    """Keeps the MoveIt world in sync and serves the planning services."""

    def __init__(self):
        super().__init__('motion_planner')

        self.collision_objects: dict[str, CollisionObject] = {}
        self.attached: set[str] = set()
        # Last pose pushed to MoveIt per world object (jitter filter).
        self._published: dict[str, Pose] = {}
        # Objects whose attach/detach is in flight; the sync must skip them.
        self._transitioning: set[str] = set()
        self._state_lock = Lock()
        self._client_lock = Lock()
        self._sync_done = Event()
        self._sync_done.set()
        self._joint_positions: dict[str, float] = {}

        # Motion scaling parameters (overridable via ROS2 params)
        self._vel_scaling = self.get_parameter(

            '~vel_scaling',

            value=float(MOTION_PLANNING_VEL_SCALING_FACTOR),

            description='Velocity scaling factor for motion planning'

        ).value

        self._acc_scaling = self.get_parameter(

            '~acc_scaling',

            value=float(MOTION_PLANNING_ACC_SCALING_FACTOR),

            description='Acceleration scaling factor for motion planning'

        ).value

        # Blocking MoveIt calls need a node that keeps spinning while this
        # node's service callbacks wait for their responses.
        self._client_node = Node('motion_planner_clients')
        self._client_executor = SingleThreadedExecutor()
        self._client_executor.add_node(self._client_node)
        self._client_thread = Thread(target=self._client_executor.spin,
                                     daemon=True)
        self._client_thread.start()

        self._apply_scene = self._client_node.create_client(
            ApplyPlanningScene, '/apply_planning_scene')
        self._plan_client = self._client_node.create_client(
            GetMotionPlan, '/plan_kinematic_path')
        self._cartesian_client = self._client_node.create_client(
            GetCartesianPath, '/compute_cartesian_path')
        self._ik_client = self._client_node.create_client(
            GetPositionIK, '/compute_ik')
        self._client_node.create_subscription(
            JointState, JOINT_STATE_TOPIC, self._on_joint_state,
            qos_profile_sensor_data)

        scene_group = MutuallyExclusiveCallbackGroup()
        plan_group = MutuallyExclusiveCallbackGroup()
        attach_group = MutuallyExclusiveCallbackGroup()
        self.create_subscription(ObjectArray, OBJECT_TOPIC, self._sync_scene,
                                 10, callback_group=scene_group)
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



    def _on_joint_state(self, message: JointState) -> None:
        self._joint_positions = dict(zip(message.name, message.position))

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
            self._sync_done.wait(SCENE_UPDATE_TIMEOUT_S)
            return self._call(client, request, timeout_s)

    def _sync_scene(self, message: ObjectArray) -> None:
        """Perception signal: mirror object poses into the MoveIt world."""
        if not self._client_lock.acquire(blocking=False):
            return  # planning or a scene update is running; next message
        try:
            if (not self._apply_scene.service_is_ready()
                    or not self._sync_done.is_set()):
                return
            scene = PlanningScene()
            scene.is_diff = True
            sent: dict[str, CollisionObject] = {}
            with self._state_lock:
                frozen = self.attached | self._transitioning
                seen = set()
                for estimate in message.objects:
                    if (estimate.kind not in MIRRORED_KINDS
                            or estimate.id in frozen):
                        continue
                    seen.add(estimate.id)
                    last = self._published.get(estimate.id)
                    if last is not None and not _moved(last,
                                                       estimate.pose.pose):
                        continue
                    sent[estimate.id] = _to_collision_object(
                        estimate.id, estimate.pose.pose, estimate.pose.header,
                        _dimensions(estimate.size))
                removed = [object_id for object_id in self._published
                           if object_id not in seen]
            scene.world.collision_objects = list(sent.values())
            for object_id in removed:
                stale_object = CollisionObject()
                stale_object.id = object_id
                stale_object.operation = CollisionObject.REMOVE
                scene.world.collision_objects.append(stale_object)
            if not scene.world.collision_objects:
                return

            request = ApplyPlanningScene.Request()
            request.scene = scene
            self._sync_done.clear()
            future = self._apply_scene.call_async(request)
            future.add_done_callback(
                partial(self._commit_sync, sent, removed))
        finally:
            self._client_lock.release()

    def _commit_sync(self, sent: dict[str, CollisionObject],
                     removed: list[str], future) -> None:
        """Record a sync as applied only if MoveIt accepted it."""
        try:
            if future.exception() is not None or not future.result().success:
                self.get_logger().warning('scene sync was not applied; '
                                          'will retry on the next message')
                return
            with self._state_lock:
                frozen = self.attached | self._transitioning
                for object_id, collision_object in sent.items():
                    if object_id in frozen:
                        continue
                    self.collision_objects[object_id] = collision_object
                    self._published[object_id] = collision_object.pose
                for object_id in removed:
                    self._published.pop(object_id, None)
                    self.collision_objects.pop(object_id, None)
        finally:
            self._sync_done.set()

    def _apply_scene_update(self, scene: PlanningScene) -> bool:
        """Apply a diff from the caller thread and wait without blocking rclpy."""
        if not self._client_lock.acquire(timeout=SCENE_UPDATE_TIMEOUT_S):
            return False
        try:
            if not self._apply_scene.service_is_ready():
                return False
            request = ApplyPlanningScene.Request()
            request.scene = scene
            future = self._apply_scene.call_async(request)
        finally:
            self._client_lock.release()
        done = Event()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(SCENE_UPDATE_TIMEOUT_S):
            future.cancel()
            return False
        if future.exception() is not None:
            return False
        success = future.result().success
        if not success:
            self.get_logger().warning('MoveIt rejected the planning scene update')
        return success

    def _attach(self, object_id: str,
                link_name: str = ROBOT_ATTACH_LINK) -> tuple[bool, str]:
        """Attach the object at the grasp point; the cube sits at the TCP.

        Internal state changes only after MoveIt accepted the update.
        """
        with self._state_lock:
            if object_id in self.attached:
                return False, f'{object_id} is already attached'
            collision_object = self.collision_objects.get(object_id)
            if collision_object is None:
                return False, f'unknown object {object_id}'
            attached_object = AttachedCollisionObject()
            attached_object.link_name = link_name
            attached_object.touch_links = ROBOT_TOUCH_LINKS
            attached_object.object = deepcopy(collision_object)
            attached_object.object.header.frame_id = link_name
            attached_object.object.pose = Pose()
            # The cube centre is the fingertip point, one finger length along
            # the hand z axis (the tcp frame coincides with the hand frame).
            attached_object.object.pose.position.z = ROBOT_TCP_OFFSET_FROM_HAND_M
            attached_object.object.pose.orientation.w = 1.0
            self._transitioning.add(object_id)

        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [attached_object]
        ok = False
        try:
            ok = self._apply_scene_update(scene)
        finally:
            with self._state_lock:
                if ok:
                    self.attached.add(object_id)
                    self._published.pop(object_id, None)
                self._transitioning.discard(object_id)
        return (True, '') if ok else (
            False, 'MoveIt rejected or timed out the attach update')

    def _detach(self, object_id: str, world_pose: PoseStamped | None = None,
                link_name: str = ROBOT_ATTACH_LINK) -> tuple[bool, str]:
        """Detach the object and optionally re-add it at ``world_pose``."""
        with self._state_lock:
            if object_id not in self.attached:
                return False, f'{object_id} is not attached'
            attached_object = AttachedCollisionObject()
            attached_object.link_name = link_name
            attached_object.object.id = object_id
            attached_object.object.operation = CollisionObject.REMOVE

            scene = PlanningScene()
            scene.is_diff = True
            scene.robot_state.is_diff = True
            scene.robot_state.attached_collision_objects = [attached_object]
            placed = None
            if world_pose is not None:
                previous = self.collision_objects.get(object_id)
                dimensions = (list(previous.primitives[0].dimensions)
                              if previous is not None and previous.primitives
                              else [CUBE_SIZE_M] * 3)
                placed = _to_collision_object(
                    object_id, world_pose.pose, world_pose.header, dimensions)
                scene.world.collision_objects = [placed]
            self._transitioning.add(object_id)

        ok = False
        try:
            ok = self._apply_scene_update(scene)
        finally:
            with self._state_lock:
                if ok:
                    self.attached.discard(object_id)
                    if placed is not None:
                        self.collision_objects[object_id] = placed
                        self._published[object_id] = placed.pose
                    else:
                        # Next perception message re-adds it where it is.
                        self._published.pop(object_id, None)
                self._transitioning.discard(object_id)
        return (True, '') if ok else (
            False, 'MoveIt rejected or timed out the detach update')

    def _motion_request(self, constraints: Constraints,
                        start_state: RobotState | None,
                        probe: bool) -> GetMotionPlan.Request:
        request = GetMotionPlan.Request()
        motion_plan_request = request.motion_plan_request
        motion_plan_request.group_name = ROBOT_GROUP_NAME
        motion_plan_request.num_planning_attempts = (
            PROBE_NUM_PLAN_ATTEMPTS if probe
            else MOTION_PLANNING_NUM_PLAN_ATTEMPTS)
        motion_plan_request.allowed_planning_time = (
            PROBE_ALLOWED_PLAN_TIME if probe
            else MOTION_PLANNING_ALLOWED_PLAN_TIME)
        _configure_motion(motion_plan_request, start_state)
        motion_plan_request.goal_constraints = [constraints]
        return request

    def _solve(self, request: GetMotionPlan.Request) -> PlanResult:
        response = self._call_locked(self._plan_client, request,
                                     PLAN_CALL_TIMEOUT_S)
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
        position_constraint = PositionConstraint()
        position_constraint.header = goal.header
        position_constraint.link_name = ROBOT_TCP_LINK
        position_constraint.constraint_region.primitives = [
            SolidPrimitive(type=SolidPrimitive.SPHERE,
                           dimensions=[MOTION_PLANNING_GOAL_TOLERANCE_M])]
        region_pose = Pose()
        region_pose.position = goal.pose.position
        region_pose.orientation.w = 1.0
        position_constraint.constraint_region.primitive_poses = [region_pose]
        position_constraint.weight = 1.0

        orientation_tolerance = MOTION_PLANNING_ORIENTATION_TOLERANCE
        orientation_constraint = OrientationConstraint()
        orientation_constraint.header = goal.header
        orientation_constraint.link_name = ROBOT_TCP_LINK
        orientation_constraint.orientation = goal.pose.orientation
        orientation_constraint.absolute_x_axis_tolerance = orientation_tolerance
        orientation_constraint.absolute_y_axis_tolerance = orientation_tolerance
        orientation_constraint.absolute_z_axis_tolerance = orientation_tolerance
        orientation_constraint.weight = 1.0

        constraints = Constraints()
        constraints.position_constraints = [position_constraint]
        constraints.orientation_constraints = [orientation_constraint]
        return self._solve(self._motion_request(constraints, start_state,
                                                probe))

    def _plan_to_joints(self, goal: RobotState,
                        start_state: RobotState | None = None,
                        probe: bool = False) -> PlanResult:
        """Plan to an exact arm configuration (an IK solution).

        Fixes the IK branch at the pre-pose, so the straight descent that
        follows starts on the same branch the grasp IK was solved on.
        """
        joint_constraints = []
        for name, position in _joints(goal).items():
            joint_constraint = JointConstraint()
            joint_constraint.joint_name = name
            joint_constraint.position = position
            joint_constraint.tolerance_above = JOINT_GOAL_TOLERANCE_RAD
            joint_constraint.tolerance_below = JOINT_GOAL_TOLERANCE_RAD
            joint_constraint.weight = 1.0
            joint_constraints.append(joint_constraint)
        constraints = Constraints()
        constraints.joint_constraints = joint_constraints
        return self._solve(self._motion_request(constraints, start_state,
                                                probe))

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
        request.max_step = MOTION_PLANNING_CARTESIAN_MAX_STEP_M
        request.jump_threshold = MOTION_PLANNING_CARTESIAN_JUMP_THRESHOLD
        request.avoid_collisions = True
        _configure_motion(request, start_state)

        response = self._call_locked(self._cartesian_client, request,
                                     CARTESIAN_CALL_TIMEOUT_S)
        if response is None:
            cartesian = PlanResult(
                False, reason='cartesian service unavailable or timed out')
        elif response.fraction >= MOTION_PLANNING_CARTESIAN_MIN_FRACTION:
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
        ik_request.timeout = Duration(sec=0, nanosec=int(IK_TIMEOUT_S * 1e9))
        ik_request.robot_state = _seed_state(seed)
        response = self._call_locked(self._ik_client, request,
                                     IK_CALL_TIMEOUT_S)
        if (response is None
                or response.error_code.val != MoveItErrorCodes.SUCCESS):
            return None
        return response.solution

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
            cost = (_joint_distance(reference, _joints(pre_ik))
                    + _joint_distance(_joints(pre_ik), _joints(tcp_ik)))
            scored.append((cost, len(scored), target, pre_ik))
        scored.sort(key=lambda item: (item[0], item[1]))
        return [(target, pre_ik) for _, _, target, pre_ik in scored], failed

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


    def plan_grasp_object(self, obj: ObjectEstimate) -> list[Grasp]:
        """Four top grasps for a cube, one per face, fingers face-aligned."""
        if obj.kind != ObjectType.CUBE:
            return []
        grasps = []
        for tcp_orientation in _face_orientations(obj.pose.pose.orientation):
            tcp_pose = deepcopy(obj.pose)
            tcp_pose.pose.position.z += GRASP_TCP_OFFSET_M
            tcp_pose.pose.orientation = tcp_orientation
            grasps.append(Grasp(
                object_id=obj.id, tcp_pose=tcp_pose,
                approach=Vector3(x=0.0, y=0.0, z=-1.0)))
        return grasps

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
        goal.header.frame_id = PLANNING_FRAME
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
            tcp_pose = deepcopy(slot_pose)
            tcp_pose.pose.position.z += PLACE_TCP_OFFSET_M + PLACE_CLEARANCE_M
            tcp_pose.pose.orientation = orientation
            places.append(Place(object_id=grasp.object_id, slot_id=slot_id,
                                tcp_pose=tcp_pose,
                                approach=Vector3(x=0.0, y=0.0, z=-1.0)))
        return places

    def _srv_plan_grasp_object(self, request, response):
        started = time.monotonic()
        kind = OBJECT_KINDS.get(request.kind)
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
        limit = int(_optional(request, 'plan_limit', 0)) or GRASP_PLAN_LIMIT
        ranked, failed = self._rank_targets(grasps, start_state)

        plans, feasible, reason = [], 0, 'no grasp candidate has an IK solution'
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
            feasible += 1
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

        reason = 'no release orientation has an IK solution'
        for place, pre_ik in ranked:
            approach, descend, failure = self._plan_with_descent(
                place, pre_ik, start_state)
            if failure:
                reason = failure
                continue
            response.success = True
            response.pre_pose = _pre_pose(place)
            response.tcp_pose = place.tcp_pose
            response.release_opening_m = place.opening_m
            response.approach_trajectory = approach.trajectory
            _set_if_present(response, 'descend_trajectory', descend.trajectory)
            self.get_logger().info(
                f'plan_drop_object {request.slot_id}: '
                f'{time.monotonic() - started:.2f} s')
            return response

        response.success = False
        response.reason = reason
        self.get_logger().info(
            f'plan_drop_object {request.slot_id} failed: {reason} '
            f'({time.monotonic() - started:.2f} s)')
        return response

    def _srv_plan_move_to_pose(self, request, response):
        started = time.monotonic()
        plan = self.plan_to_pose(
            request.position, request.orientation, request.cartesian,
            start_state=_request_start_state(request),
            allow_joint_fallback=not _optional(
                request, 'disable_joint_fallback', False))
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



# Planning-specific constants (moved from types.py)
GRASP_ORIENTATION_COUNT = 4
MOTION_PLANNING_NUM_PLAN_ATTEMPTS = 10
MOTION_PLANNING_ALLOWED_PLAN_TIME = 5.0
MOTION_PLANNING_VEL_SCALING_FACTOR = 0.8
MOTION_PLANNING_ACC_SCALING_FACTOR = 0.8
MOTION_PLANNING_GOAL_TOLERANCE_M = 0.005
MOTION_PLANNING_ORIENTATION_TOLERANCE = 0.1
MOTION_PLANNING_CARTESIAN_MAX_STEP_M = 0.01
MOTION_PLANNING_CARTESIAN_JUMP_THRESHOLD = 0.0
MOTION_PLANNING_CARTESIAN_MIN_FRACTION = 0.999
ROBOT_ATTACH_LINK = 'fr3_hand'
