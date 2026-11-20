"""Motion planning layer: owns the MoveIt planning scene."""
import math
from copy import deepcopy
from threading import Event, Lock

from geometry_msgs.msg import Pose, PoseArray, PoseStamped, Quaternion, Vector3
from moveit_msgs.msg import (AttachedCollisionObject, CollisionObject,
                             Constraints, MoveItErrorCodes,
                             OrientationConstraint, PlanningScene,
                             PositionConstraint, RobotState)
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath, GetMotionPlan
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Header

from .types import (CUBE_SIZE_M, GRASP_ORIENTATION_COUNT, GRASP_TCP_OFFSET_M,
                    MOTION_PLANNING_ACC_SCALING_FACTOR,
                    MOTION_PLANNING_ALLOWED_PLAN_TIME,
                    MOTION_PLANNING_CARTESIAN_JUMP_THRESHOLD,
                    MOTION_PLANNING_CARTESIAN_MAX_STEP_M,
                    MOTION_PLANNING_CARTESIAN_MIN_FRACTION,
                    MOTION_PLANNING_GOAL_TOLERANCE_M,
                    MOTION_PLANNING_NUM_PLAN_ATTEMPTS,
                    MOTION_PLANNING_ORIENTATION_TOLERANCE,
                    MOTION_PLANNING_VEL_SCALING_FACTOR, PLACE_TCP_OFFSET_M,
                    ROBOT_ATTACH_LINK, ROBOT_GROUP_NAME, ROBOT_TCP_LINK,
                    ROBOT_TCP_OFFSET_FROM_HAND_M, ROBOT_TOUCH_LINKS,
                    SCENE_UPDATE_TIMEOUT_S, Grasp, ObjectEstimate, Place,
                    PlanResult)

CUBE_TOPIC = '/ground_truth/cubes'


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
        half_angle = yaw + quarter_turn * math.pi / GRASP_ORIENTATION_COUNT
        spin = Quaternion(x=0.0, y=0.0,
                          z=math.sin(half_angle), w=math.cos(half_angle))
        orientations.append(_quaternion_product(spin, palm_down))
    return orientations


def _min_wrist_orientation(orientations: list[Quaternion],
                           reference: Quaternion) -> Quaternion:
    """Candidate requiring the smallest wrist rotation from ``reference``."""
    return max(orientations, key=lambda q: abs(
        q.x * reference.x + q.y * reference.y
        + q.z * reference.z + q.w * reference.w))


def _to_collision_object(object_id: str, pose: Pose,
                         header: Header) -> CollisionObject:
    """Build a fixed-size cube CollisionObject from a ground-truth pose."""
    local_pose = Pose()
    local_pose.orientation.w = 1.0

    collision_object = CollisionObject()
    collision_object.header = header
    collision_object.id = object_id
    collision_object.operation = CollisionObject.ADD
    collision_object.pose = pose
    collision_object.primitives = [
        SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[CUBE_SIZE_M] * 3)]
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


def _pose_key(pose: Pose) -> tuple:
    """Rounded pose tuple, used to detect real scene changes."""
    return (round(pose.position.x, 6), round(pose.position.y, 6),
            round(pose.position.z, 6), round(pose.orientation.x, 6),
            round(pose.orientation.y, 6), round(pose.orientation.z, 6),
            round(pose.orientation.w, 6))


class MotionPlanner(Node):
    """Subscribes to cube poses and keeps the MoveIt world in sync."""

    def __init__(self):
        super().__init__('motion_planner')

        self.collision_objects: dict[str, CollisionObject] = {}
        self.attached: set[str] = set()
        self._pose_keys: dict[str, tuple] = {}
        self._known: set[str] = set()
        self._state_lock = Lock()
        self._client_lock = Lock()

        self._apply_scene = self.create_client(ApplyPlanningScene,
                                               '/apply_planning_scene')
        self._plan_client = self.create_client(GetMotionPlan,
                                               '/plan_kinematic_path')
        self._cartesian_client = self.create_client(GetCartesianPath,
                                                    '/compute_cartesian_path')
        self.create_subscription(PoseArray, CUBE_TOPIC, self.sync_scene, 10)

    def sync_scene(self, message: PoseArray) -> None:
        """Perception signal: mirror the cube poses into the MoveIt world."""
        if not self._client_lock.acquire(blocking=False):
            return
        try:
            if not self._apply_scene.service_is_ready():
                return
            collision_objects = {
                f'cube_{index}': _to_collision_object(
                    f'cube_{index}', pose, message.header)
                for index, pose in enumerate(message.poses)}
            with self._state_lock:
                pose_keys = {object_id: _pose_key(collision_object.pose)
                             for object_id, collision_object
                             in collision_objects.items()
                             if object_id not in self.attached}
                if pose_keys == self._pose_keys:
                    return
                self.collision_objects = collision_objects
                self._pose_keys = pose_keys

                scene = PlanningScene()
                scene.is_diff = True
                scene.world.collision_objects = [
                    collision_object for object_id, collision_object
                    in collision_objects.items()
                    if object_id not in self.attached]
                for object_id in (self._known - set(collision_objects)
                                  - self.attached):
                    stale_object = CollisionObject()
                    stale_object.id = object_id
                    stale_object.operation = CollisionObject.REMOVE
                    scene.world.collision_objects.append(stale_object)
                self._known = set(collision_objects)

            request = ApplyPlanningScene.Request()
            request.scene = scene
            self._apply_scene.call_async(request)
        finally:
            self._client_lock.release()

    def _apply_scene_update(self, scene: PlanningScene) -> bool:
        """Apply a diff from the caller thread and wait without blocking rclpy."""
        with self._client_lock:
            if not self._apply_scene.service_is_ready():
                return False
            request = ApplyPlanningScene.Request()
            request.scene = scene
            future = self._apply_scene.call_async(request)
        done = Event()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(SCENE_UPDATE_TIMEOUT_S):
            return False
        success = future.result().success
        if not success:
            self.get_logger().warning('MoveIt rejected the planning scene update')
        return success

    def attach(self, object_id: str,
               link_name: str = ROBOT_ATTACH_LINK) -> bool:
        """Attach the object at the grasp point; the cube sits at the TCP."""
        with self._state_lock:
            collision_object = self.collision_objects.get(object_id)
            if collision_object is None:
                return False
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
            self.attached.add(object_id)

        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [attached_object]
        return self._apply_scene_update(scene)

    def detach(self, object_id: str,
               world_pose: PoseStamped | None = None) -> bool:
        """Detach the object and optionally re-add it at ``world_pose``."""
        with self._state_lock:
            if object_id not in self.attached:
                return False
            attached_object = AttachedCollisionObject()
            attached_object.link_name = ROBOT_ATTACH_LINK
            attached_object.object.id = object_id
            attached_object.object.operation = CollisionObject.REMOVE
            self.attached.discard(object_id)

            scene = PlanningScene()
            scene.is_diff = True
            scene.robot_state.is_diff = True
            scene.robot_state.attached_collision_objects = [attached_object]
            if world_pose is not None:
                collision_object = _to_collision_object(
                    object_id, world_pose.pose, world_pose.header)
                self.collision_objects[object_id] = collision_object
                self._pose_keys[object_id] = _pose_key(world_pose.pose)
                scene.world.collision_objects = [collision_object]
        return self._apply_scene_update(scene)

    def _call_planner(self, client, request):
        """Call a planning service; serialized with scene updates."""
        with self._client_lock:
            return client.call(request)

    def _plan(self, goal: PoseStamped,
              start_state: RobotState | None = None) -> PlanResult:
        """Plan in joint space to ``goal`` and return MoveIt's timed trajectory."""
        request = GetMotionPlan.Request()
        motion_plan_request = request.motion_plan_request
        motion_plan_request.group_name = ROBOT_GROUP_NAME
        motion_plan_request.num_planning_attempts = (
            MOTION_PLANNING_NUM_PLAN_ATTEMPTS)
        motion_plan_request.allowed_planning_time = (
            MOTION_PLANNING_ALLOWED_PLAN_TIME)
        motion_plan_request.max_velocity_scaling_factor = (
            MOTION_PLANNING_VEL_SCALING_FACTOR)
        motion_plan_request.max_acceleration_scaling_factor = (
            MOTION_PLANNING_ACC_SCALING_FACTOR)
        if start_state is not None:
            motion_plan_request.start_state = start_state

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
        motion_plan_request.goal_constraints = [constraints]

        plan_response = self._call_planner(self._plan_client, request)
        plan_response = plan_response.motion_plan_response
        if plan_response.error_code.val != MoveItErrorCodes.SUCCESS:
            return PlanResult(
                False, error_code=plan_response.error_code.val,
                reason=f'planning failed with error code '
                       f'{plan_response.error_code.val}')
        return PlanResult(True, trajectory=plan_response.trajectory)

    def plan_line(self, goal: PoseStamped,
                  start_state: RobotState | None = None) -> PlanResult:
        """Prefer a straight-line move, but fall back to joint-space planning.

        KDL can lose the IK branch part-way through a long Cartesian descent;
        joint-space planning still reaches the same pose from another branch.
        """
        request = GetCartesianPath.Request()
        request.header = goal.header
        request.group_name = ROBOT_GROUP_NAME
        request.link_name = ROBOT_TCP_LINK
        request.waypoints = [goal.pose]
        request.max_step = MOTION_PLANNING_CARTESIAN_MAX_STEP_M
        request.jump_threshold = MOTION_PLANNING_CARTESIAN_JUMP_THRESHOLD
        request.avoid_collisions = True
        request.max_velocity_scaling_factor = (
            MOTION_PLANNING_VEL_SCALING_FACTOR)
        request.max_acceleration_scaling_factor = (
            MOTION_PLANNING_ACC_SCALING_FACTOR)
        if start_state is not None:
            request.start_state = start_state

        response = self._call_planner(self._cartesian_client, request)
        if response.fraction >= MOTION_PLANNING_CARTESIAN_MIN_FRACTION:
            return PlanResult(True, trajectory=response.solution)

        cartesian = PlanResult(
            False, error_code=response.error_code.val,
            reason=f'cartesian path covered {response.fraction:.1%}')
        joint = self._plan(goal, start_state)
        return joint if joint.ok else cartesian

    def grasp_candidates(self, obj: ObjectEstimate) -> list[Grasp]:
        """Four top grasps, one per cube face."""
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
                      start_state: RobotState | None = None) -> PlanResult:
        """Plan to the pre-grasp/pre-place pose; descent is separate."""
        pre_pose = _offset_pose(target.tcp_pose, target.approach,
                                -target.pre_offset_m)
        return self._plan(pre_pose, start_state)

    def plan_retreat(self, target: Grasp | Place,
                     start_state: RobotState | None = None) -> PlanResult:
        """Plan straight back along the approach direction."""
        retreat_pose = _offset_pose(target.tcp_pose, target.approach,
                                    -target.pre_offset_m)
        return self.plan_line(retreat_pose, start_state)

    def make_place(self, grasp: Grasp, slot_id: str,
                   slot_pose: PoseStamped) -> Place:
        """Build the release pose from the slot cube and the held grasp."""
        tcp_pose = deepcopy(slot_pose)
        tcp_pose.pose.position.z += PLACE_TCP_OFFSET_M
        tcp_pose.pose.orientation = _min_wrist_orientation(
            _face_orientations(slot_pose.pose.orientation),
            grasp.tcp_pose.pose.orientation)
        return Place(object_id=grasp.object_id, slot_id=slot_id,
                     tcp_pose=tcp_pose,
                     approach=Vector3(x=0.0, y=0.0, z=-1.0))
