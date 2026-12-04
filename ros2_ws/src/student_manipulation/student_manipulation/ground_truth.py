import re
from threading import Lock

import rclpy
from geometry_msgs.msg import Pose, PoseArray, PoseStamped, TransformStamped, Vector3
from rclpy.node import Node
from student_manipulation_msgs.msg import ObjectArray, ObjectEstimate as ObjectEstimateMsg
from tf2_msgs.msg import TFMessage

from .types import CUBE_SIZE_M, OBJECT_TOPIC, ObjectEstimate, ObjectType

CUBE = re.compile(r'^cube_(\d+)$')
CUBE_LABELS = ('red', 'green', 'blue')
KIND_TO_MSG = {
    ObjectType.CUBE: ObjectArray.CUBE,
    ObjectType.DRAWER: ObjectArray.DRAWER,
    ObjectType.TABLE: ObjectArray.TABLE,
}


class CubeGroundTruth(Node):
    def __init__(self):
        super().__init__('cube_ground_truth')
        self.declare_parameter('gz_topic', '/world/franka_table/pose/info')
        self.declare_parameter('frame_id', 'world')
        self.declare_parameter('rate_hz', 30.0)
        self.declare_parameter('cube_size', CUBE_SIZE_M)
        import gz.transport13 as transport
        from gz.msgs10.pose_v_pb2 import Pose_V
        self._lock = Lock()
        self._cubes = []
        self._stamp = None
        self._poses = self.create_publisher(PoseArray, '/ground_truth/cubes', 10)
        self._tf = self.create_publisher(TFMessage, '/ground_truth/cube_tf', 10)
        self._objects = self.create_publisher(ObjectArray, OBJECT_TOPIC, 10)
        self._gz = transport.Node()
        topic = self.get_parameter('gz_topic').value
        if not self._gz.subscribe(Pose_V, topic, self._on_pose_info):
            raise RuntimeError(f'cannot subscribe to {topic}')
        rate = max(float(self.get_parameter('rate_hz').value), 1.0)
        self.create_timer(1.0 / rate, self._publish)

    def _on_pose_info(self, msg):
        cubes = []
        for source in msg.pose:
            match = CUBE.match(source.name)
            if match:
                cubes.append((
                    int(match.group(1)), source.name,
                    source.position.x, source.position.y, source.position.z,
                    source.orientation.x, source.orientation.y,
                    source.orientation.z, source.orientation.w))
        cubes.sort(key=lambda cube: cube[0])
        with self._lock:
            self._cubes = cubes
            self._stamp = (msg.header.stamp.sec, msg.header.stamp.nsec)

    def estimates(self) -> list[ObjectEstimate]:
        with self._lock:
            cubes = list(self._cubes)
            stamp = self._stamp
        if stamp is None:
            return []
        frame_id = self.get_parameter('frame_id').value
        size = float(self.get_parameter('cube_size').value)
        estimates = []
        for index, name, x, y, z, qx, qy, qz, qw in cubes:
            pose = PoseStamped()
            pose.header.frame_id = frame_id
            pose.header.stamp.sec, pose.header.stamp.nanosec = stamp
            pose.pose.position.x, pose.pose.position.y = x, y
            pose.pose.position.z = z
            pose.pose.orientation.x, pose.pose.orientation.y = qx, qy
            pose.pose.orientation.z, pose.pose.orientation.w = qz, qw
            estimates.append(ObjectEstimate(
                id=name,
                label=CUBE_LABELS[index % len(CUBE_LABELS)],
                pose=pose,
                size=Vector3(x=size, y=size, z=size),
                kind=ObjectType.CUBE))
        return estimates

    def _object_array(self, cubes, stamp) -> ObjectArray:
        frame_id = self.get_parameter('frame_id').value
        size = float(self.get_parameter('cube_size').value)
        message = ObjectArray()
        for index, name, x, y, z, qx, qy, qz, qw in cubes:
            estimate = ObjectEstimateMsg()
            estimate.id = name
            estimate.label = CUBE_LABELS[index % len(CUBE_LABELS)]
            estimate.pose.header.frame_id = frame_id
            estimate.pose.header.stamp.sec, estimate.pose.header.stamp.nanosec = stamp
            estimate.pose.pose.position.x, estimate.pose.pose.position.y = x, y
            estimate.pose.pose.position.z = z
            estimate.pose.pose.orientation.x, estimate.pose.pose.orientation.y = qx, qy
            estimate.pose.pose.orientation.z, estimate.pose.pose.orientation.w = qz, qw
            estimate.size = Vector3(x=size, y=size, z=size)
            estimate.kind = KIND_TO_MSG[ObjectType.CUBE]
            estimate.confidence = 1.0
            message.objects.append(estimate)
        return message

    def _publish(self):
        with self._lock:
            cubes = list(self._cubes)
            stamp = self._stamp
        if stamp is None:
            return
        array = PoseArray()
        array.header.frame_id = self.get_parameter('frame_id').value
        array.header.stamp.sec, array.header.stamp.nanosec = stamp
        transforms = []
        for _, name, x, y, z, qx, qy, qz, qw in cubes:
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = x, y, z
            pose.orientation.x, pose.orientation.y = qx, qy
            pose.orientation.z, pose.orientation.w = qz, qw
            array.poses.append(pose)
            transform = TransformStamped()
            transform.header = array.header
            transform.child_frame_id = name
            transform.transform.translation.x = x
            transform.transform.translation.y = y
            transform.transform.translation.z = z
            transform.transform.rotation = pose.orientation
            transforms.append(transform)
        self._poses.publish(array)
        self._tf.publish(TFMessage(transforms=transforms))
        self._objects.publish(self._object_array(cubes, stamp))


def main():
    rclpy.init()
    node = CubeGroundTruth()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
