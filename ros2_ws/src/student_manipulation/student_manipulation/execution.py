"""Execution layer interface."""
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from moveit_msgs.msg import RobotTrajectory
from rclpy.action import ActionClient
from trajectory_msgs.msg import JointTrajectoryPoint

from .types import ExecutionResult, Grasp, Place

# Execution-specific constants (moved from types.py)
ACTION_SERVER_TIMEOUT_S = 5.0
ARM_ACTION = '/fr3_arm_controller/follow_joint_trajectory'
GRIPPER_ACTION = '/fr3_gripper/follow_joint_trajectory'
GRIPPER_FINGER_JOINTS = ['fr3_finger_joint1', 'fr3_finger_joint2']
GRIPPER_FINGER_COUNT = 2
GRIPPER_MIN_OPENING_M = 0.0
GRIPPER_MAX_OPENING_M = 0.08
GRIPPER_MOVE_DURATION_S = 0.2


def _send_goal(node: rclpy.node.Node, client: ActionClient,
               goal: FollowJointTrajectory.Goal) -> ExecutionResult:
    """Send one trajectory goal and evaluate the controller result."""
    send_goal_future = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, send_goal_future)
    goal_handle = send_goal_future.result()
    if goal_handle is None or not goal_handle.accepted:
        return ExecutionResult(False, reason='trajectory rejected')

    result_future = goal_handle.get_result_async()
    rclpy.spin_until_future_complete(node, result_future)
    result = result_future.result().result
    if result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
        return ExecutionResult(False, reason=result.error_string)
    return ExecutionResult(True)


def execute(trajectory: RobotTrajectory) -> ExecutionResult:
    """Send the joint names MoveIt reported; the controller maps them by name."""
    node = rclpy.create_node('trajectory_executor')
    try:
        client = ActionClient(node, FollowJointTrajectory, ARM_ACTION)
        if not client.wait_for_server(timeout_sec=ACTION_SERVER_TIMEOUT_S):
            return ExecutionResult(False, reason=f'{ARM_ACTION} unavailable')

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = trajectory.joint_trajectory
        return _send_goal(node, client, goal)
    finally:
        node.destroy_node()


def set_gripper(opening_m: float) -> ExecutionResult:
    """Command the total finger separation and wait for the controller."""
    opening_m = min(max(opening_m, GRIPPER_MIN_OPENING_M),
                    GRIPPER_MAX_OPENING_M)
    point = JointTrajectoryPoint()
    point.positions = [opening_m / GRIPPER_FINGER_COUNT] * GRIPPER_FINGER_COUNT
    point.time_from_start = Duration(sec=GRIPPER_MOVE_DURATION_S)

    node = rclpy.create_node('gripper_executor')
    try:
        client = ActionClient(node, FollowJointTrajectory, GRIPPER_ACTION)
        if not client.wait_for_server(timeout_sec=ACTION_SERVER_TIMEOUT_S):
            return ExecutionResult(False, reason=f'{GRIPPER_ACTION} unavailable')

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = GRIPPER_FINGER_JOINTS
        goal.trajectory.points = [point]
        return _send_goal(node, client, goal)
    finally:
        node.destroy_node()


def close_gripper(grasp: Grasp) -> ExecutionResult:
    return set_gripper(grasp.close_opening_m)


def open_gripper(place: Place) -> ExecutionResult:
    return set_gripper(place.opening_m)