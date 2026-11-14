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

from .types import (CUBE_SIZE_M, GRASP_OPENING_M, GRASP_ORIENTATION_COUNT,
                    GRASP_PRE_OFFSET_M, GRASP_TCP_OFFSET_M,
                    MOTION_PLANNING_ACC_SCALING_FACTOR,
                    MOTION_PLANNING_ALLOWED_PLAN_TIME,
                    MOTION_PLANNING_CARTESIAN_JUMP_THRESHOLD,
                    MOTION_PLANNING_CARTESIAN_MAX_STEP_M,
                    MOTION_PLANNING_CARTESIAN_MIN_FRACTION,
                    MOTION_PLANNING_GOAL_TOLERANCE_M,
                    MOTION_PLANNING_NUM_PLAN_ATTEMPTS,
                    MOTION_PLANNING_ORIENTATION_TOLERANCE,
                    MOTION_PLANNING_VEL_SCALING_FACTOR, PLACE_OPENING_M,
                    PLACE_PRE_OFFSET_M, PLACE_TCP_OFFSET_M, ROBOT_ATTACH_LINK,
                    ROBOT_GROUP_NAME, ROBOT_TCP_LINK,
                    ROBOT_TCP_OFFSET_FROM_HAND_M, ROBOT_TOUCH_LINKS,
                    SCENE_SYNC_PERIOD_S, SCENE_UPDATE_TIMEOUT_S, Grasp,
                    ObjectEstimate, Place, PlanResult)


def quaternion_product(left: Quaternion, right: Quaternion) -> Quaternion:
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


def to_collision_object(object_id: str, pose: Pose, header: Header,
                        size_m: float = CUBE_SIZE_M) -> CollisionObject:
    """Build a fixed-size cube CollisionObject from a ground-truth pose."""
    local_pose = Pose()
    local_pose.orientation.w = 1.0

    collision_object = CollisionObject()
    collision_object.header = header
    collision_object.id = object_id
    collision_object.operation = CollisionObject.ADD
    collision_object.pose = pose
    collision_object.primitives = [
        SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[size_m] * 3)]
    collision_object.primitive_poses = [local_pose]
    return collision_object


def offset_pose(pose: PoseStamped, direction: Vector3,
                distance_m: float) -> PoseStamped:
    """Return a copy of ``pose`` moved ``distance_m`` along ``direction``."""
    offset = deepcopy(pose)
    offset.pose.position.x += direction.x * distance_m
    offset.pose.position.y += direction.y * distance_m
    offset.pose.position.z += direction.z * distance_m
    return offset


def pose_key(pose: Pose) -> tuple:
    """Rounded pose tuple, used to detect real scene changes."""
    return (round(pose.position.x, 6), round(pose.position.y, 6),
            round(pose.position.z, 6), round(pose.orientation.x, 6),
            round(pose.orientation.y, 6), round(pose.orientation.z, 6),
            round(pose.orientation.w, 6))


def grasp_candidates(obj: ObjectEstimate, *,
                     tcp_offset_m: float = GRASP_TCP_OFFSET_M,
                     opening_m: float = GRASP_OPENING_M,
                     pre_offset_m: float = GRASP_PRE_OFFSET_M) -> list[Grasp]:
    """Four top grasps; the fingers are orthogonal to one of the cube faces."""
    cube_orientation = obj.pose.pose.orientation
    palm_down = Quaternion(x=1.0, y=0.0, z=0.0, w=0.0)

    grasps = []
    for quarter_turn in range(GRASP_ORIENTATION_COUNT):
        half_angle = quarter_turn * math.pi / GRASP_ORIENTATION_COUNT
        spin = Quaternion(x=0.0, y=0.0,
                          z=math.sin(half_angle), w=math.cos(half_angle))
        tcp_pose = deepcopy(obj.pose)
        tcp_pose.pose.position.z += tcp_offset_m
        tcp_pose.pose.orientation = quaternion_product(
            cube_orientation, quaternion_product(spin, palm_down))
        grasps.append(Grasp(
            object_id=obj.id,
            tcp_pose=tcp_pose,
            approach=Vector3(x=0.0, y=0.0, z=-1.0),
            opening_m=opening_m,
            pre_offset_m=pre_offset_m))
    return grasps


def place_pose(object_id: str, slot_id: str, slot_pose: PoseStamped,
               tcp_orientation: Quaternion, *,
               tcp_offset_m: float = PLACE_TCP_OFFSET_M,
               pre_offset_m: float = PLACE_PRE_OFFSET_M,
               opening_m: float = PLACE_OPENING_M) -> Place:
    """Build the release pose from the target cube centre and the held yaw."""
    tcp_pose = deepcopy(slot_pose)
    tcp_pose.pose.position.z += tcp_offset_m
    tcp_pose.pose.orientation = tcp_orientation
    return Place(
        object_id=object_id, slot_id=slot_id, tcp_pose=tcp_pose,
        approach=Vector3(x=0.0, y=0.0, z=-1.0),
        pre_offset_m=pre_offset_m, opening_m=opening_m)


class MotionPlanner(Node):
    """Subscribes to cube poses and keeps the MoveIt world in sync."""

    def __init__(self):
        super().__init__('motion_planner')
        self.declare_parameter('cube_topic', '/ground_truth/cubes')
        self.declare_parameter('cube_size', CUBE_SIZE_M)
        self.declare_parameter('group_name', ROBOT_GROUP_NAME)
        self.declare_parameter('tcp_link', ROBOT_TCP_LINK)
        self.declare_parameter('attach_link', ROBOT_ATTACH_LINK)
        self.declare_parameter('scene_sync_period', SCENE_SYNC_PERIOD_S)
        self.declare_parameter('num_planning_attempts',
                               MOTION_PLANNING_NUM_PLAN_ATTEMPTS)
        self.declare_parameter('allowed_planning_time',
                               MOTION_PLANNING_ALLOWED_PLAN_TIME)
        self.declare_parameter('velocity_scaling_factor',
                               MOTION_PLANNING_VEL_SCALING_FACTOR)
        self.declare_parameter('acceleration_scaling_factor',
                               MOTION_PLANNING_ACC_SCALING_FACTOR)
        self.declare_parameter('goal_tolerance', MOTION_PLANNING_GOAL_TOLERANCE_M)
        self.declare_parameter('orientation_tolerance',
                               MOTION_PLANNING_ORIENTATION_TOLERANCE)
        self.declare_parameter('cartesian_max_step',
                               MOTION_PLANNING_CARTESIAN_MAX_STEP_M)
        self.declare_parameter('cartesian_jump_threshold',
                               MOTION_PLANNING_CARTESIAN_JUMP_THRESHOLD)
        self.declare_parameter('cartesian_min_fraction',
                               MOTION_PLANNING_CARTESIAN_MIN_FRACTION)
        self.declare_parameter('grasp_tcp_offset', GRASP_TCP_OFFSET_M)
        self.declare_parameter('grasp_opening', GRASP_OPENING_M)
        self.declare_parameter('grasp_pre_offset', GRASP_PRE_OFFSET_M)
        self.declare_parameter('place_tcp_offset', PLACE_TCP_OFFSET_M)
        self.declare_parameter('place_opening', PLACE_OPENING_M)
        self.declare_parameter('place_pre_offset', PLACE_PRE_OFFSET_M)

        self.collision_objects: dict[str, CollisionObject] = {}
        self.attached: set[str] = set()
        self._pose_keys: dict[str, tuple] = {}
        self._known: set[str] = set()
        self._dirty = False
        self._planning = False
        self._state_lock = Lock()
        self._client_lock = Lock()

        self._apply_scene = self.create_client(ApplyPlanningScene,
                                               '/apply_planning_scene')
        self._plan_client = self.create_client(GetMotionPlan,
                                               '/plan_kinematic_path')
        self._cartesian_client = self.create_client(GetCartesianPath,
                                                    '/compute_cartesian_path')
        self.create_subscription(
            PoseArray, self.get_parameter('cube_topic').value, self._on_cubes, 10)
        self.create_timer(
            float(self.get_parameter('scene_sync_period').value),
            self._flush_scene)

    def _on_cubes(self, message: PoseArray):
        cube_size = float(self.get_parameter('cube_size').value)
        collision_objects = {
            f'cube_{index}': to_collision_object(
                f'cube_{index}', pose, message.header, cube_size)
            for index, pose in enumerate(message.poses)}
        pose_keys = {object_id: pose_key(collision_object.pose)
                     for object_id, collision_object
                     in collision_objects.items()}
        with self._state_lock:
            if pose_keys == self._pose_keys:
                return
            self.collision_objects = collision_objects
            self._pose_keys = pose_keys
            self._dirty = True

    def sync_scene(self) -> bool:
        """Apply the current cubes and return whether MoveIt accepted them."""
        with self._state_lock:
            self._dirty = True
        scene = self._build_scene()
        if scene is None:
            return True
        return self._apply_scene_update(scene)

    def _build_scene(self) -> PlanningScene | None:
        """Build the next scene diff, or return None when nothing changed."""
        with self._state_lock:
            if not self._dirty:
                return None
            scene = PlanningScene()
            scene.is_diff = True
            scene.world.collision_objects = [
                collision_object for object_id, collision_object
                in self.collision_objects.items()
                if object_id not in self.attached]
            for object_id in (self._known - set(self.collision_objects)
                              - self.attached):
                stale_object = CollisionObject()
                stale_object.id = object_id
                stale_object.operation = CollisionObject.REMOVE
                scene.world.collision_objects.append(stale_object)
            self._known = set(self.collision_objects)
            self._dirty = False
            return scene

    def _flush_scene(self) -> None:
        """Timer callback; never block the executor on a service response."""
        with self._state_lock:
            if self._planning:
                return
        scene = self._build_scene()
        if scene is None:
            return
        request = ApplyPlanningScene.Request()
        request.scene = scene
        if not self._client_lock.acquire(blocking=False):
            return
        try:
            if not self._apply_scene.service_is_ready():
                return
            future = self._apply_scene.call_async(request)
        finally:
            self._client_lock.release()
        future.add_done_callback(self._check_scene_result)

    def _check_scene_result(self, future) -> None:
        if not future.result().success:
            self.get_logger().warning('MoveIt rejected the planning scene update')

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

    def attach(self, object_id: str, link_name: str | None = None) -> bool:
        """Attach the object at the grasp point; the cube sits at the TCP."""
        link_name = link_name or str(self.get_parameter('attach_link').value)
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
            attached_object.link_name = str(
                self.get_parameter('attach_link').value)
            attached_object.object.id = object_id
            attached_object.object.operation = CollisionObject.REMOVE
            self.attached.discard(object_id)

            scene = PlanningScene()
            scene.is_diff = True
            scene.robot_state.is_diff = True
            scene.robot_state.attached_collision_objects = [attached_object]
            if world_pose is not None:
                collision_object = to_collision_object(
                    object_id, world_pose.pose, world_pose.header,
                    float(self.get_parameter('cube_size').value))
                self.collision_objects[object_id] = collision_object
                self._pose_keys[object_id] = pose_key(world_pose.pose)
                scene.world.collision_objects = [collision_object]
        return self._apply_scene_update(scene)

    def _call_planner(self, client, request):
        """Call a planning service, pausing scene updates while it runs."""
        with self._state_lock:
            self._planning = True
        try:
            with self._client_lock:
                return client.call(request)
        finally:
            with self._state_lock:
                self._planning = False

    def plan(self, goal: PoseStamped,
             start_state: RobotState | None = None) -> PlanResult:
        """Plan in joint space to ``goal`` and return MoveIt's timed trajectory."""
        if not self.sync_scene():
            return PlanResult(False, reason='planning scene not available')

        request = GetMotionPlan.Request()
        motion_plan_request = request.motion_plan_request
        motion_plan_request.group_name = str(self.get_parameter('group_name').value)
        motion_plan_request.num_planning_attempts = int(
            self.get_parameter('num_planning_attempts').value)
        motion_plan_request.allowed_planning_time = float(
            self.get_parameter('allowed_planning_time').value)
        motion_plan_request.max_velocity_scaling_factor = float(
            self.get_parameter('velocity_scaling_factor').value)
        motion_plan_request.max_acceleration_scaling_factor = float(
            self.get_parameter('acceleration_scaling_factor').value)
        if start_state is not None:
            motion_plan_request.start_state = start_state

        tolerance = float(self.get_parameter('goal_tolerance').value)
        position_constraint = PositionConstraint()
        position_constraint.header = goal.header
        position_constraint.link_name = str(self.get_parameter('tcp_link').value)
        position_constraint.constraint_region.primitives = [
            SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[tolerance])]
        region_pose = Pose()
        region_pose.position = goal.pose.position
        region_pose.orientation.w = 1.0
        position_constraint.constraint_region.primitive_poses = [region_pose]
        position_constraint.weight = 1.0

        orientation_tolerance = float(
            self.get_parameter('orientation_tolerance').value)
        orientation_constraint = OrientationConstraint()
        orientation_constraint.header = goal.header
        orientation_constraint.link_name = position_constraint.link_name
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

    def plan_cartesian(self, goal: PoseStamped,
                       start_state: RobotState | None = None) -> PlanResult:
        """Plan a straight-line move of the TCP to ``goal``."""
        if not self.sync_scene():
            return PlanResult(False, reason='planning scene not available')

        request = GetCartesianPath.Request()
        request.header = goal.header
        request.group_name = str(self.get_parameter('group_name').value)
        request.link_name = str(self.get_parameter('tcp_link').value)
        request.waypoints = [goal.pose]
        request.max_step = float(self.get_parameter('cartesian_max_step').value)
        request.jump_threshold = float(
            self.get_parameter('cartesian_jump_threshold').value)
        request.avoid_collisions = True
        request.max_velocity_scaling_factor = float(
            self.get_parameter('velocity_scaling_factor').value)
        request.max_acceleration_scaling_factor = float(
            self.get_parameter('acceleration_scaling_factor').value)
        if start_state is not None:
            request.start_state = start_state

        cartesian_response = self._call_planner(self._cartesian_client, request)
        min_fraction = float(self.get_parameter('cartesian_min_fraction').value)
        if cartesian_response.fraction < min_fraction:
            return PlanResult(
                False, error_code=cartesian_response.error_code.val,
                reason=f'cartesian path covered '
                       f'{cartesian_response.fraction:.1%}')
        return PlanResult(True, trajectory=cartesian_response.solution)

    def plan_line(self, goal: PoseStamped,
                  start_state: RobotState | None = None) -> PlanResult:
        """Prefer a straight-line move, but fall back to joint-space planning.

        KDL can lose the IK branch part-way through a long Cartesian descent;
        joint-space planning still reaches the same pose from another branch.
        """
        cartesian = self.plan_cartesian(goal, start_state)
        if cartesian.ok:
            return cartesian
        joint = self.plan(goal, start_state)
        return joint if joint.ok else cartesian

    def grasp_candidates(self, obj: ObjectEstimate) -> list[Grasp]:
        """Grasp candidates using the parameters configured on this node."""
        return grasp_candidates(
            obj,
            tcp_offset_m=float(self.get_parameter('grasp_tcp_offset').value),
            opening_m=float(self.get_parameter('grasp_opening').value),
            pre_offset_m=float(self.get_parameter('grasp_pre_offset').value))

    def plan_to_grasp(self, grasp: Grasp,
                      start_state: RobotState | None = None) -> PlanResult:
        """Plan to the pre-grasp pose; the descent is a separate straight move."""
        pre_grasp_pose = offset_pose(grasp.tcp_pose, grasp.approach,
                                     -grasp.pre_offset_m)
        return self.plan(pre_grasp_pose, start_state)

    def plan_to_place(self, place: Place,
                      start_state: RobotState | None = None) -> PlanResult:
        """Plan to the pre-place pose; the descent is a separate straight move."""
        pre_place_pose = offset_pose(place.tcp_pose, place.approach,
                                     -place.pre_offset_m)
        return self.plan(pre_place_pose, start_state)

    def plan_retreat(self, pose: PoseStamped, approach: Vector3,
                     distance_m: float,
                     start_state: RobotState | None = None) -> PlanResult:
        """Plan back along ``approach`` to the pre-grasp/pre-place height."""
        return self.plan_line(offset_pose(pose, approach, -distance_m),
                              start_state)

    def make_place(self, object_id: str, slot_id: str, slot_pose: PoseStamped,
                   tcp_orientation: Quaternion) -> Place:
        """Build a Place from the configured offsets and the held orientation."""
        return place_pose(
            object_id, slot_id, slot_pose, tcp_orientation,
            tcp_offset_m=float(self.get_parameter('place_tcp_offset').value),
            pre_offset_m=float(self.get_parameter('place_pre_offset').value),
            opening_m=float(self.get_parameter('place_opening').value))
