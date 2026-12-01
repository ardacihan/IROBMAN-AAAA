"""Data structures shared by the perception, planning and execution layers."""
import math
from dataclasses import dataclass
from enum import Enum

from geometry_msgs.msg import PoseStamped, Vector3
from moveit_msgs.msg import RobotTrajectory

CUBE_SIZE_M = 0.045  # spawn_scene.py and cubes_target.yaml

# Motion planning parameters (used by planning.py)
MOTION_PLANNING_NUM_PLAN_ATTEMPTS = 1
MOTION_PLANNING_ALLOWED_PLAN_TIME = 1.0
MOTION_PLANNING_VEL_SCALING_FACTOR = 1.0
MOTION_PLANNING_ACC_SCALING_FACTOR = 1.0
MOTION_PLANNING_GOAL_TOLERANCE_M = 0.005
MOTION_PLANNING_ORIENTATION_TOLERANCE = 0.1
MOTION_PLANNING_CARTESIAN_MAX_STEP_M = 0.01
MOTION_PLANNING_CARTESIAN_JUMP_THRESHOLD = 0.0
MOTION_PLANNING_CARTESIAN_MIN_FRACTION = 0.999

# Robot model constants (used by planning.py and other modules)
ROBOT_GROUP_NAME = 'fr3_arm'
ROBOT_TCP_LINK = 'fr3_hand_tcp'
ROBOT_TCP_OFFSET_FROM_HAND_M = 0.1034  # fingertip distance below fr3_hand
ROBOT_ATTACH_LINK = 'fr3_hand'
ROBOT_TOUCH_LINKS = ['fr3_hand', 'fr3_hand_tcp', 'fr3_link8',
                     'fr3_leftfinger', 'fr3_rightfinger']

# Stacking demo: each tower is red (bottom), blue (middle), green (top).
# These are also used by stack.py and task.py
STACK_COLOR_ORDER = ('red', 'blue', 'green')
STACK_TOWER_COUNT = 4

# Grasp parameters (used by Grasp dataclass and stack.py)
GRASP_ORIENTATION_COUNT = 4
GRASP_PRE_OFFSET_M = 0.20
GRASP_OPENING_M = 0.07
GRASP_CLOSE_OPENING_M = 0.04

# Place parameters (used by Place dataclass and task.py)
PLACE_TCP_OFFSET_M = ROBOT_TCP_OFFSET_FROM_HAND_M
PLACE_PRE_OFFSET_M = 0.20  # pre-place height, also used for the retreat
PLACE_OPENING_M = 0.08
PLACE_CLEARANCE_M = 0.005  # release the cube just above its slot

# Cube labelling
SCENE_UPDATE_TIMEOUT_S = 5.0
SCENE_CUBE_YAW_LIMIT_RAD = math.pi / 4


def cube_label(index: int) -> str:
    """Colour of cube ``index``: red, blue, green, then repeat."""
    return STACK_COLOR_ORDER[index % len(STACK_COLOR_ORDER)]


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
    confidence: float = 1.0


@dataclass
class PlanResult:
    ok: bool
    trajectory: RobotTrajectory | None = None
    error_code: int = 0
    reason: str = ''


@dataclass
class ExecutionResult:
    ok: bool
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