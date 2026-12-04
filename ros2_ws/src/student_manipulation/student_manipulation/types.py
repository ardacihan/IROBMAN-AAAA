"""Data structures shared by the perception, planning and execution layers."""
from dataclasses import dataclass
from enum import Enum

from geometry_msgs.msg import PoseStamped, Vector3
from moveit_msgs.msg import RobotTrajectory

CUBE_SIZE_M = 0.045  # matches cubes_target.yaml and the lab cubes

OBJECT_TOPIC = '/objects'

# Robot model constants (used by planning.py and other modules)
ROBOT_GROUP_NAME = 'fr3_arm'
ROBOT_TCP_LINK = 'fr3_hand_tcp'
ROBOT_TCP_OFFSET_FROM_HAND_M = 0.1034  # fingertip distance below fr3_hand
ROBOT_ATTACH_LINK = 'fr3_hand'
ROBOT_TOUCH_LINKS = ['fr3_hand', 'fr3_hand_tcp', 'fr3_link8',
                     'fr3_leftfinger', 'fr3_rightfinger']

# Grasp parameters (used by the Grasp dataclass)
GRASP_PRE_OFFSET_M = 0.20
GRASP_OPENING_M = 0.07
GRASP_CLOSE_OPENING_M = 0.04

# Place parameters (used by the Place dataclass)
PLACE_TCP_OFFSET_M = ROBOT_TCP_OFFSET_FROM_HAND_M
PLACE_PRE_OFFSET_M = 0.20  # pre-place height, also used for the retreat
PLACE_OPENING_M = 0.08
PLACE_CLEARANCE_M = 0.005  # release the cube just above its slot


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
    visible: bool = True
    dirty: bool = False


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