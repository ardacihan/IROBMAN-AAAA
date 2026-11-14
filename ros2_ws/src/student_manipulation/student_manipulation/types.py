"""Data structures shared by the perception, planning and execution layers."""
from dataclasses import dataclass
from enum import Enum

from geometry_msgs.msg import PoseStamped, Vector3
from moveit_msgs.msg import RobotTrajectory

CUBE_SIZE_M = 0.045  # spawn_scene.py and cubes_target.yaml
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
GRIPPER_MOVE_DURATION_S = 1
ACTION_SERVER_TIMEOUT_S = 5.0

OBJECT_DEFAULT_CONFIDENCE = 1.0

SCENE_SYNC_PERIOD_S = 0.5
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

MOTION_PLANNING_NUM_PLAN_ATTEMPTS = 10
MOTION_PLANNING_ALLOWED_PLAN_TIME = 5.0
MOTION_PLANNING_VEL_SCALING_FACTOR = 0.2
MOTION_PLANNING_ACC_SCALING_FACTOR = 0.2
MOTION_PLANNING_GOAL_TOLERANCE_M = 0.005
MOTION_PLANNING_ORIENTATION_TOLERANCE = 0.1
MOTION_PLANNING_CARTESIAN_MAX_STEP_M = 0.005
MOTION_PLANNING_CARTESIAN_JUMP_THRESHOLD = 0.0
MOTION_PLANNING_CARTESIAN_MIN_FRACTION = 0.999

STACK_CUBE_COUNT = 2
STACK_PICK_INDEX = 0
STACK_PLACE_INDEX = 1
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
