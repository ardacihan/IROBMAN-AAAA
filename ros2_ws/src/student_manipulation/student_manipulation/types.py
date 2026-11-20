"""Data structures shared by the perception, planning and execution layers."""
import math
from dataclasses import dataclass
from enum import Enum

from geometry_msgs.msg import PoseStamped, Vector3
from moveit_msgs.msg import RobotTrajectory

CUBE_SIZE_M = 0.045  # spawn_scene.py and cubes_target.yaml

# Stacking demo: each tower is red (bottom), blue (middle), green (top).
STACK_COLOR_ORDER = ('red', 'blue', 'green')
STACK_TOWER_COUNT = 4


def cube_label(index: int) -> str:
    """Colour of cube ``index``: red, blue, green, then repeat."""
    return STACK_COLOR_ORDER[index % len(STACK_COLOR_ORDER)]


# Cube scene spawning: 3n cubes, free random placement. Labels follow the stack
# colour order, so every tower starts on a red cube.
SCENE_CUBE_COUNT = 12
SCENE_CUBE_MAX_COUNT = 21
SCENE_CUBE_DEFAULT_SEED = 1
SCENE_CUBE_RGB = {
    'red': (0.85, 0.04, 0.04),
    'green': (0.04, 0.65, 0.08),
    'blue': (0.04, 0.12, 0.85),
}
SCENE_CUBE_MASS_KG = 0.066
SCENE_CUBE_SPAWN_Z_M = 0.8255  # 3 mm above the table top so the cube settles
SCENE_CUBE_SPAWN_X_MIN_M = 0.35
SCENE_CUBE_SPAWN_X_MAX_M = 0.71
SCENE_CUBE_SPAWN_Y_MIN_M = -0.22
SCENE_CUBE_SPAWN_Y_MAX_M = 0.22
# Gripper clearance; also above the circumscribed-circle bound, so cubes never
# overlap at any yaw.
SCENE_CUBE_MIN_SEPARATION_M = 0.08
# Tower bases need room for the three-cube tower and the descending gripper.
SCENE_TOWER_MIN_SEPARATION_M = 0.16
# A cube picked next to a built tower must clear the hand-mounted camera.
SCENE_TOWER_CUBE_MIN_SEPARATION_M = 0.13
SCENE_CUBE_SPAWN_MAX_ATTEMPTS = 2000
SCENE_CUBE_YAW_LIMIT_RAD = math.pi / 4

GAZEBO_WORLD_NAME = 'franka_table'
GAZEBO_SERVICE_TIMEOUT_S = 90.0
GAZEBO_SERVICE_POLL_INTERVAL_S = 1.0
GAZEBO_SERVICE_LIST_TIMEOUT_S = 5.0
GAZEBO_CREATE_TIMEOUT_S = 10.0
GAZEBO_CREATE_REQUEST_TIMEOUT_MS = 5000

ROBOT_GROUP_NAME = 'fr3_arm'
ROBOT_TCP_LINK = 'fr3_hand_tcp'
ROBOT_TCP_OFFSET_FROM_HAND_M = 0.1034  # fingertip distance below fr3_hand
ROBOT_ATTACH_LINK = 'fr3_hand'
ROBOT_TOUCH_LINKS = ['fr3_hand', 'fr3_hand_tcp', 'fr3_link8',
                     'fr3_leftfinger', 'fr3_rightfinger']

ARM_ACTION = '/fr3_arm_controller/follow_joint_trajectory'
GRIPPER_ACTION = '/fr3_gripper/follow_joint_trajectory'
GRIPPER_FINGER_JOINTS = ['fr3_finger_joint1', 'fr3_finger_joint2']
GRIPPER_FINGER_COUNT = 2
GRIPPER_MIN_OPENING_M = 0.0
GRIPPER_MAX_OPENING_M = 0.08
GRIPPER_MOVE_DURATION_S = 0.2
ACTION_SERVER_TIMEOUT_S = 5.0

OBJECT_DEFAULT_CONFIDENCE = 1.0

SCENE_UPDATE_TIMEOUT_S = 5.0

# fr3_hand_tcp is coincident with fr3_hand in the loaded URDF, so the
# commanded TCP must sit one finger length above the cube centre.
GRASP_TCP_OFFSET_M = ROBOT_TCP_OFFSET_FROM_HAND_M
GRASP_ORIENTATION_COUNT = 4
# Pre-grasp height; the straight descent to the grasp is one Cartesian move and
# the retreat returns to the same height.
GRASP_PRE_OFFSET_M = 0.20
GRASP_OPENING_M = 0.07
GRASP_CLOSE_OPENING_M = 0.04

PLACE_TCP_OFFSET_M = ROBOT_TCP_OFFSET_FROM_HAND_M
PLACE_PRE_OFFSET_M = 0.20  # pre-place height, also used for the retreat
PLACE_OPENING_M = 0.08
PLACE_CLEARANCE_M = 0.005  # release the cube just above its slot

MOTION_PLANNING_NUM_PLAN_ATTEMPTS = 1
MOTION_PLANNING_ALLOWED_PLAN_TIME = 1.0
MOTION_PLANNING_VEL_SCALING_FACTOR = 1.0
MOTION_PLANNING_ACC_SCALING_FACTOR = 1.0
MOTION_PLANNING_GOAL_TOLERANCE_M = 0.005
MOTION_PLANNING_ORIENTATION_TOLERANCE = 0.1
MOTION_PLANNING_CARTESIAN_MAX_STEP_M = 0.01
MOTION_PLANNING_CARTESIAN_JUMP_THRESHOLD = 0.0
MOTION_PLANNING_CARTESIAN_MIN_FRACTION = 0.999

STACK_WAIT_TIMEOUT_S = 60.0
STACK_POLL_INTERVAL_S = 0.1
STACK_SETTLE_TIME_S = 2.0


class ObjectType(Enum):
    CUBE = 'cube'
    DRAWER = 'drawer'
    TABLE = 'table'


@dataclass
class ObjectEstimate:
    id: str                    # stable unique id, e.g. "cube_red_0"
    label: str                 # colour or class, e.g. "red"
    pose: PoseStamped          # explicit frame and observation timestamp
    size: Vector3              # full extents in metres
    kind: ObjectType
    confidence: float = OBJECT_DEFAULT_CONFIDENCE


@dataclass
class PlanResult:
    ok: bool
    trajectory: RobotTrajectory | None = None
    error_code: int = 0
    reason: str = ''


@dataclass
class Grasp:
    object_id: str             # ObjectEstimate.id this grasp refers to
    tcp_pose: PoseStamped      # TCP pose when closed (fr3_hand_tcp in this lab)
    approach: Vector3          # unit travel direction, pre-grasp -> grasp
    pre_offset_m: float = GRASP_PRE_OFFSET_M
    opening_m: float = GRASP_OPENING_M    # total finger separation while approaching
    close_opening_m: float = GRASP_CLOSE_OPENING_M  # total finger separation to command when closing
    attach_link: str = ROBOT_ATTACH_LINK


@dataclass
class Place:
    object_id: str             # ObjectEstimate.id being placed
    slot_id: str               # stable target slot id
    tcp_pose: PoseStamped      # TCP pose when the object is released
    approach: Vector3          # unit travel direction, pre-place -> place
    pre_offset_m: float = PLACE_PRE_OFFSET_M
    opening_m: float = PLACE_OPENING_M    # total finger separation when releasing


@dataclass
class ExecutionResult:
    ok: bool
    reason: str = ''
    final_joint_error: float = 0.0
    measured_opening: float | None = None
