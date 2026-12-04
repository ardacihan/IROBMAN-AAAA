import os
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from student_manipulation_msgs.srv import ExecutePlannedTrajectory, SetGripper

from . import execution

execution.GRIPPER_MOVE_DURATION_S = 1


class MotionExecutor(Node):
    """Serves the functions of execution.py to the other nodes."""

    def __init__(self):
        sim = os.environ.get('LAB_MODE', 'sim') == 'sim'
        super().__init__('motion_executor',
                         parameter_overrides=[Parameter('use_sim_time', value=sim)])
        self.create_service(ExecutePlannedTrajectory,
                            '/execute_planned_trajectory',
                            self._srv_execute_planned_trajectory)
        self.create_service(SetGripper, '/set_gripper', self._srv_set_gripper)
        self.get_logger().info('Execution services ready.')

    def _srv_execute_planned_trajectory(self, request, response):
        started = time.monotonic()
        result = execution.execute(request.trajectory)
        return self._respond('execute_planned_trajectory', response, result,
                             started)

    def _srv_set_gripper(self, request, response):
        started = time.monotonic()
        result = execution.set_gripper(request.opening_m)
        return self._respond('set_gripper', response, result, started)

    def _respond(self, name, response, result, started):
        response.success = result.ok
        response.reason = result.reason
        self.get_logger().info(
            f'{name}: {"ok" if result.ok else result.reason}, '
            f'{time.monotonic() - started:.2f} s')
        return response


def main():
    rclpy.init()
    node = MotionExecutor()
    # Not rclpy.spin(): execution.py spins its own node on the global executor
    # while a request is served, so this node needs a separate one.
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
