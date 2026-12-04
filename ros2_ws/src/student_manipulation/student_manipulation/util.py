import math
from copy import deepcopy

from geometry_msgs.msg import Pose, PoseStamped, Quaternion, Vector3
from moveit_msgs.msg import CollisionObject, RobotState, RobotTrajectory
from shape_msgs.msg import SolidPrimitive
from student_manipulation_msgs.msg import Grasp as GraspMsg, GraspPlan

from .types import CUBE_SIZE_M, Grasp, Place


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
    for quarter_turn in range(4):
        half_angle = (yaw / 2.0
                      + quarter_turn * math.pi / 4)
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
    return distance > 0.001 or 2.0 * math.acos(dot) > 0.01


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
        collision_object.header.frame_id = 'world'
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


def _configure_motion(request, start_state: RobotState | None,
                      vel_scaling: float, acc_scaling: float) -> None:
    """Apply the shared speed limits and optional start state to a request."""
    request.max_velocity_scaling_factor = vel_scaling
    request.max_acceleration_scaling_factor = acc_scaling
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
            if name.startswith('fr3_joint')}


def _joint_distance(first: dict[str, float], second: dict[str, float]) -> float:
    """Summed absolute joint difference over the joints both states have."""
    return sum(abs(first[name] - second[name])
               for name in first.keys() & second.keys())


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

