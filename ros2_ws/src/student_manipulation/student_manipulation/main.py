"""Run the implemented pipeline nodes in one process."""
import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor

from .execution_service import MotionExecutor
from .ground_truth import CubeGroundTruth
from .perception import PerceptionNode
from .planning import MotionPlanner
from .task import TaskNode


def main():
    rclpy.init()
    nodes = [CubeGroundTruth(), PerceptionNode(publish_objects=False),
             MotionPlanner(), TaskNode(), MotionExecutor()]
    executor = MultiThreadedExecutor()
    for node in nodes:
        executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        for node in nodes:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
