
#!/usr/bin/env python3

import os
import array
import copy
import time
import json

import numpy as np
import cv2
from .types import CUBE_SIZE_M, OBJECT_TOPIC, ObjectType, ObjectEstimate
import rclpy

from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import String
from rclpy.executors import MultiThreadedExecutor
from std_srvs.srv import Trigger
from sensor_msgs.msg import Image, PointCloud2, CameraInfo
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, Vector3
from student_manipulation_msgs.msg import ObjectArray, ObjectEstimate as ObjectEstimateMsg

from tf2_ros import Buffer, TransformException, TransformListener
from rclpy.duration import Duration
from scipy.spatial.transform import Rotation

from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    HistoryPolicy,
    DurabilityPolicy,
    qos_profile_sensor_data
)


class PerceptionNode(Node):

    def __init__(self, publish_objects=True):

        sim = os.environ.get('LAB_MODE', 'sim') == 'sim'
        super().__init__('student_perception', parameter_overrides=[Parameter('use_sim_time', value=sim)])

        self.publish_objects = publish_objects
        self.bridge = CvBridge()

        # Batch configuration
        self.batch = []
        self.batch_size = 5
        self.capture_requested = False
        self.processing = False
        self.tf_buffer = Buffer()
        self.camera_info = None

        # Points within this vertical distance from the estimated top are selected.
        self.top_face_threshold = 0.01  # metres

        # QoS for PointCloud2
        self.points_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        # Pending messages indexed by integer seconds
        self.pending_points = {}
        self.pending_colors = {}
        self.max_pending = 10

        # Subscribers
        self.points_sub = self.create_subscription(
            PointCloud2,
            '/zed_x_mini/rgbd/points',
            self.on_points,
            self.points_qos
        )

        self.color_sub = self.create_subscription(
            Image,
            '/zed_x_mini/rgbd/image',
            self.on_color,
            qos_profile_sensor_data
        )

        self.camera_info_sub = self.create_subscription(
            CameraInfo,
            '/zed_x_mini/rgbd/camera_info',
            self.on_camera_info,
            qos_profile_sensor_data
        )

        self.tf_listener = TransformListener(
            self.tf_buffer,
            self
        )

        # Publishers
        output_qos = QoSProfile(
            depth=2,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.points_pub = self.create_publisher(
            PointCloud2,
            '/student_task/mean_points',
            output_qos
        )

        self.image_pub = self.create_publisher(
            Image,
            '/student_task/mean_image',
            output_qos
        )

        self.estimates_pub = self.create_publisher(
            String,
            '/student_task/object_estimates',
            10
        )

        self.objects_pub = self.create_publisher(
            ObjectArray,
            OBJECT_TOPIC,
            10
        )

        self.detect_objects_srv = self.create_service(
            Trigger,
            '/student_task/detect_objects',
            self.on_detect_objects
        )

        self.get_logger().info(
            'Perception node initialized - exact integer-second synchronization'
        )

    def on_camera_info(self, msg):
        # Intrinsic camera matrix and distortion coefficients. For example fx, fy etc
        self.camera_info = msg

    def on_detect_objects(self, request, response):
        if self.capture_requested or self.processing:
            response.success = False
            response.message = "A capture or processing operation is already in progress."
            return response

        if self.camera_info is None:
            response.success = False
            response.message = "CameraInfo has not been received yet."
            return response

        self.batch.clear()
        self.pending_points.clear()
        self.pending_colors.clear()

        self.capture_requested = True

        response.success = True
        response.message = (
            f"Capture started. Waiting for {self.batch_size} synchronized RGB/PointCloud2 pairs."
        )

        self.get_logger().info(response.message)
        return response

    def on_points(self, msg):
        if not self.capture_requested:
            return

        sec = msg.header.stamp.sec
        self.pending_points[sec] = msg
        self.try_synchronize(sec)
        self.clean_pending(self.pending_points)

    def on_color(self, msg):
        if not self.capture_requested:
            return

        sec = msg.header.stamp.sec
        self.pending_colors[sec] = msg
        self.try_synchronize(sec)
        self.clean_pending(self.pending_colors)

    def try_synchronize(self, sec):
        if not self.capture_requested:
            return

        if sec not in self.pending_points or sec not in self.pending_colors:
            return

        pointcloud = self.pending_points.pop(sec)
        color = self.pending_colors.pop(sec)

        self.batch.append((pointcloud, color))
        self.get_logger().info(
            f"Capture progress: {len(self.batch)}/{self.batch_size} synchronized pairs"
        )

        if len(self.batch) < self.batch_size:
            return

        self.capture_requested = False
        self.processing = True

        try:
            self.process_batch()
        except Exception as exc:
            self.get_logger().error(f"Processing error: {exc}")
        finally:
            self.batch.clear()
            self.pending_points.clear()
            self.pending_colors.clear()
            self.processing = False
            self.get_logger().info("Perception service operation finished.")

    def clean_pending(self, pending):
        if len(pending) > self.max_pending:
            oldest = sorted(pending.keys())[:len(pending) - self.max_pending]
            for sec in oldest:
                del pending[sec]

    def detect_blocks(self, image):

        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)

        color_ranges = {

            'yellow': [
                (np.array([18, 100, 70]), np.array([38, 255, 255]))
            ],

            'blue': [
                (np.array([90, 100, 50]), np.array([135, 255, 255]))
            ],

            'green': [
                (np.array([38, 70, 50]), np.array([90, 255, 255]))
            ],

            'red': [
                (np.array([0, 100, 60]), np.array([10, 255, 255])),
                (np.array([170, 100, 60]), np.array([180, 255, 255]))
            ]
        }

        kernel = np.ones((5, 5), np.uint8)

        annotated = image.copy()
        detections = []

        for color_name, ranges in color_ranges.items():

            mask = np.zeros(hsv.shape[:2], dtype=np.uint8)

            for lower, upper in ranges:

                current_mask = cv2.inRange(
                    hsv,
                    lower,
                    upper
                )

                mask = cv2.bitwise_or(mask, current_mask)

            mask = cv2.morphologyEx(
                mask,
                cv2.MORPH_OPEN,
                kernel
            )

            mask = cv2.morphologyEx(
                mask,
                cv2.MORPH_CLOSE,
                kernel
            )

            contours, _ = cv2.findContours(
                mask,
                cv2.RETR_EXTERNAL,
                cv2.CHAIN_APPROX_SIMPLE
            )

            for contour in contours:

                area = cv2.contourArea(contour)

                if area < 500:
                    continue

                x, y, w, h = cv2.boundingRect(contour)

                if w < 15 or h < 15:
                    continue

                full_object_mask = np.zeros(image.shape[:2], dtype=np.uint8)
                cv2.drawContours(
                    full_object_mask,
                    [contour],
                    -1,
                    255,
                    thickness=cv2.FILLED
                )
                object_mask = full_object_mask[y:y+h, x:x+w] > 0

                detections.append({
                    'color': color_name,
                    'box': (x, y, w, h),
                    'area': area,
                    'mask': object_mask
                })

                color_bgr = self.get_color_bgr(color_name)

                cv2.rectangle(
                    annotated,
                    (x, y),
                    (x + w, y + h),
                    color_bgr,
                    3
                )

                label = f'{color_name} ({int(area)} px)'

                cv2.putText(
                    annotated,
                    label,
                    (x, max(y - 10, 25)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.7,
                    color_bgr,
                    2
                )

        return annotated, detections

    def get_color_bgr(self, color_name):
        colors = {
            'yellow': (0, 255, 255),
            'blue': (255, 0, 0),
            'green': (0, 255, 0),
            'red': (0, 0, 255)
        }
        return colors[color_name]


    def _lookup_transform(self, target, source, stamp=None):
        try:
            return self.tf_buffer.lookup_transform(
                target, source,
                stamp if stamp is not None else rclpy.time.Time(),
                timeout=Duration(seconds=1.0)
            )
        except TransformException:
            if stamp is None:
                raise
            return self.tf_buffer.lookup_transform(
                target, source, rclpy.time.Time(),
                timeout=Duration(seconds=1.0)
            )

    def transform_points_to_base(self, points_camera, header):
        if points_camera.shape[0] == 0:
            return np.empty((0, 3), dtype=np.float32)

        transform = self._lookup_transform(
            'fr3_link0',
            header.frame_id,
            rclpy.time.Time.from_msg(header.stamp)
        )

        tr = transform.transform.translation
        q = transform.transform.rotation

        T = np.eye(4, dtype=np.float64)
        T[:3, :3] = Rotation.from_quat(
            [q.x, q.y, q.z, q.w]
        ).as_matrix()
        T[:3, 3] = [tr.x, tr.y, tr.z]

        points_h = np.column_stack((
            points_camera.astype(np.float64),
            np.ones(points_camera.shape[0], dtype=np.float64)
        ))
        return (points_h @ T.T)[:, :3].astype(np.float32)

    def project_base_point_to_image(self, point_base, header):

        if self.camera_info is None:
            self.get_logger().warning(
                'CameraInfo has not been received; cannot project center_base'
            )
            return None

        transform = self._lookup_transform(
            'fr3_link0',
            header.frame_id,
            rclpy.time.Time.from_msg(header.stamp)
        )

        tr = transform.transform.translation
        q = transform.transform.rotation

        T_camera_to_base = np.eye(4, dtype=np.float64)
        T_camera_to_base[:3, :3] = Rotation.from_quat(
            [q.x, q.y, q.z, q.w]
        ).as_matrix()
        T_camera_to_base[:3, 3] = [tr.x, tr.y, tr.z]

        # Invert the camera -> robot-base transform to obtain base -> camera.
        T_base_to_camera = np.linalg.inv(T_camera_to_base)

        point_base_h = np.array(
            [point_base[0], point_base[1], point_base[2], 1.0],
            dtype=np.float64
        )
        point_camera = (T_base_to_camera @ point_base_h)[:3]

        # A point behind the camera cannot be projected into the image.
        if not np.isfinite(point_camera).all() or point_camera[2] <= 0.0:
            return None

        K = np.asarray(self.camera_info.k, dtype=np.float64).reshape(3, 3)
        D = np.asarray(self.camera_info.d, dtype=np.float64)

        # cv2.projectPoints also accounts for the distortion coefficients.
        image_points, _ = cv2.projectPoints(
            point_camera.reshape(1, 1, 3),
            np.zeros((3, 1), dtype=np.float64),
            np.zeros((3, 1), dtype=np.float64),
            K,
            D
        )

        u, v = image_points.reshape(2)
        return int(round(u)), int(round(v))

    def draw_center_marker(self, image, pixel):
        u, v = pixel
        height, width = image.shape[:2]

        if not (0 <= u < width and 0 <= v < height):
            self.get_logger().warning(
                f'Projected center ({u}, {v}) is outside image bounds'
            )
            return False

        cv2.circle(image, (u, v), 5, (255, 255, 255), thickness=-1)

        return True

    def extract_top_face(self, points_base):
        if points_base.shape[0] == 0:
            return np.empty((0, 3), dtype=np.float32), np.nan

        reference_top_z = np.percentile(points_base[:, 2], 98)
        top_mask = (
            points_base[:, 2] >=
            reference_top_z - self.top_face_threshold
        )
        return points_base[top_mask], float(reference_top_z)


    def find_four_corners(self, top_points):

        if top_points.shape[0] < 4:
            return None

        points_2d = top_points[:, :2].astype(np.float32)
        hull = cv2.convexHull(points_2d)
        perimeter = cv2.arcLength(hull, True)

        for factor in np.arange(0.005, 0.101, 0.005):

            epsilon = factor * perimeter

            approx = cv2.approxPolyDP(
                hull,
                epsilon,
                True
            )

            if len(approx) == 4:
                corners_2d = approx.reshape(4, 2)

                z_top = np.median(top_points[:, 2])

                corners_3d = np.column_stack((
                    corners_2d,
                    np.full(4, z_top)
                ))

                return corners_3d.astype(np.float32)

        return None

    def calculate_yaw(self, corners):
        # I dont know if the corners will ever be adjacent. I hope they will
        edge = corners[3] - corners[2]
        yaw = np.arctan2(edge[1], edge[0])
        return yaw

    def draw_yaw(self, image, center_pixel, yaw, length=50):

        u, v = center_pixel

        # Calculate the endpoint of the orientation vector
        end_u = int(u + length * np.cos(yaw))
        end_v = int(v - length * np.sin(yaw))

        # Draw orientation line
        cv2.arrowedLine(
            image,
            (u, v),
            (end_u, end_v),
            (255, 255, 255),
            thickness=3,
            tipLength=0.25
        )

    def build_objects_estimates(self, detections, header):
        objects = []

        for detection in detections:
            center = detection.get('center_base')
            yaw = detection.get('yaw')

            if center is None or yaw is None:
                continue

            q = Rotation.from_euler('z', yaw).as_quat()

            pose = PoseStamped()
            pose.header.frame_id = "fr3_link0"
            pose.header.stamp = header.stamp

            pose.pose.position.x = float(center[0])
            pose.pose.position.y = float(center[1])
            pose.pose.position.z = float(center[2] - CUBE_SIZE_M / 2)

            pose.pose.orientation.x = float(q[0])
            pose.pose.orientation.y = float(q[1])
            pose.pose.orientation.z = float(q[2])
            pose.pose.orientation.w = float(q[3])

            objects.append(ObjectEstimate(
                id=detection["id"],
                label=detection["color"],
                pose=pose,
                size=Vector3(
                    x=float(CUBE_SIZE_M),
                    y=float(CUBE_SIZE_M),
                    z=float(CUBE_SIZE_M)),
                kind=ObjectType.CUBE))

        return objects

    def publish_object_estimates(self, objects):
        serialized_objects = []

        for obj in objects:
            pose = obj.pose
            serialized_objects.append({
                "id": obj.id,
                "label": obj.label,
                "kind": obj.kind.value,
                "confidence": float(getattr(obj, "confidence", 1.0)),
                "size": {
                    "x": float(obj.size.x),
                    "y": float(obj.size.y),
                    "z": float(obj.size.z)
                },
                "pose": {
                    "header": {
                        "frame_id": pose.header.frame_id,
                        "stamp": {
                            "sec": int(pose.header.stamp.sec),
                            "nanosec": int(pose.header.stamp.nanosec)
                        }
                    },
                    "position": {
                        "x": float(pose.pose.position.x),
                        "y": float(pose.pose.position.y),
                        "z": float(pose.pose.position.z)
                    },
                    "orientation": {
                        "x": float(pose.pose.orientation.x),
                        "y": float(pose.pose.orientation.y),
                        "z": float(pose.pose.orientation.z),
                        "w": float(pose.pose.orientation.w)
                    }
                }
            })

        msg = String()
        msg.data = json.dumps(serialized_objects)
        self.estimates_pub.publish(msg)

        self.get_logger().info(
            f"Published {len(objects)} ObjectEstimate(s) on /student_task/object_estimates"
        )

    def publish_object_array(self, objects):
        if not self.publish_objects:
            return
        message = ObjectArray()
        kinds = {
            ObjectType.CUBE: ObjectArray.CUBE,
            ObjectType.DRAWER: ObjectArray.DRAWER,
            ObjectType.TABLE: ObjectArray.TABLE,
        }
        for obj in objects:
            estimate = ObjectEstimateMsg()
            estimate.id = obj.id
            estimate.label = obj.label
            estimate.pose = obj.pose
            estimate.size = obj.size
            estimate.kind = kinds[obj.kind]
            estimate.confidence = float(obj.confidence)
            message.objects.append(estimate)
        self.objects_pub.publish(message)

    def process_batch(self):
        total_start = time.perf_counter()

        pointclouds = [pair[0] for pair in self.batch]
        color_images = [pair[1] for pair in self.batch]

        cloud_header = pointclouds[-1].header

        transform_ready = self.tf_buffer.can_transform(
            'fr3_link0',
            cloud_header.frame_id,
            rclpy.time.Time(),
            timeout=Duration(seconds=1.0)
        )

        if not transform_ready:
            self.get_logger().warning(
                'TF transformation not available for the requested timestamp. '
                'Discarding current batch.'
            )
            return

        h = pointclouds[0].height
        w = pointclouds[0].width

        t0 = time.perf_counter()
        xyz_sum = np.zeros((h, w, 3), dtype=np.float32)
        counts = np.zeros((h, w), dtype=np.uint16)

        for msg in pointclouds:
            if msg.point_step != 16:
                raise ValueError(f'Unexpected point_step: {msg.point_step}')
            if (msg.height, msg.width) != (h, w):
                raise ValueError('Point cloud dimensions differ')

            xyz = np.ndarray(
                shape=(h, w, 3),
                dtype=np.float32,
                buffer=msg.data,
                strides=(msg.row_step, msg.point_step, 4)
            )
            valid = np.isfinite(xyz).all(axis=-1) & (xyz[..., 2] > 0)
            xyz_sum += np.where(valid[..., None], xyz, 0.0)
            counts += valid

        mean_xyz = np.divide(
            xyz_sum,
            counts[..., None],
            out=np.full((h, w, 3), np.nan, dtype=np.float32),
            where=counts[..., None] > 0
        )
        t1 = time.perf_counter()

        color_sum = np.zeros((h, w, 3), dtype=np.uint32)
        for msg in color_images:
            color = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            if color.shape[:2] != (h, w):
                raise ValueError('Image and point cloud dimensions differ')
            color_sum += color.astype(np.uint32)

        mean_color = (color_sum // self.batch_size).astype(np.uint8)
        t2 = time.perf_counter()

        annotated_image, detections = self.detect_blocks(mean_color)
        t3 = time.perf_counter()

        cloud_data = np.zeros((h, w, 16), dtype=np.uint8)
        cloud_float = cloud_data.view(np.float32).reshape(h, w, 4)
        cloud_float[..., :3] = mean_xyz
        cloud_data[..., 12:15] = mean_color

        mean_cloud = copy.copy(pointclouds[-1])
        mean_cloud.header = pointclouds[-1].header
        mean_cloud.height = h
        mean_cloud.width = w
        mean_cloud.point_step = 16
        mean_cloud.row_step = 16 * w
        mean_cloud.is_bigendian = False
        mean_cloud.is_dense = False
        mean_cloud.data = array.array('B', cloud_data.tobytes())

        color_counts = {
            'red': 0,
            'blue': 0,
            'green': 0,
            'yellow': 0
        }

        for detection in detections:
            color = detection['color']
            color_counts[color] += 1
            detection['id'] = f"cube_{color}_{color_counts[color]}"

            x, y, box_w, box_h = detection['box']
            object_mask = detection['mask']
            roi_xyz = mean_xyz[y:y + box_h, x:x + box_w, :]
            object_points_camera = roi_xyz[object_mask]

            valid = (
                np.isfinite(object_points_camera).all(axis=1)
                & (object_points_camera[:, 2] > 0)
            )
            object_points_camera = object_points_camera[valid]

            if object_points_camera.shape[0] == 0:
                detection['points_base'] = np.empty((0, 3), dtype=np.float32)
                detection['top_face_points'] = np.empty((0, 3), dtype=np.float32)
                detection['reference_top_z'] = np.nan
                detection['center_base'] = None
                continue

            points_base = self.transform_points_to_base(
                object_points_camera, cloud_header
            )
            top_points, top_z = self.extract_top_face(points_base)
            corners = self.find_four_corners(top_points)

            detection['points_base'] = points_base
            detection['top_face_points'] = top_points
            detection['reference_top_z'] = top_z
            detection['center_base'] = (
                np.median(top_points, axis=0)
                if top_points.shape[0] > 0 else None
            )

            if corners is not None:
                yaw = self.calculate_yaw(corners)
                detection['corners'] = corners
                detection['yaw'] = yaw
            
            # Convert the 3D center back to image pixel coordinates and mark it.
            if detection['center_base'] is not None:
                pixel = self.project_base_point_to_image(
                    detection['center_base'],
                    cloud_header
                )


                detection['center_pixel'] = pixel

                if pixel is not None:
                    self.draw_center_marker(annotated_image, pixel)
                    if 'yaw' in detection:
                        self.draw_yaw(annotated_image, pixel, detection['yaw'])


        mean_image = self.bridge.cv2_to_imgmsg(
            annotated_image, encoding='bgr8'
        )
        mean_image.header = color_images[-1].header

        self.points_pub.publish(mean_cloud)
        self.image_pub.publish(mean_image)

        object_estimates = self.build_objects_estimates(detections, cloud_header)
        self.publish_object_estimates(object_estimates)
        self.publish_object_array(object_estimates)

        t4 = time.perf_counter()

        # I wrote a lot of logs and debugs to see the blocks perceptions performance. I can delete it later
        if not detections:
            self.get_logger().info('No colored blocks detected')
        else:
            for detection in detections:
                center = detection.get('center_base')
                if center is None:
                    self.get_logger().warning(
                        f"Detected {detection['color']} block, "
                        "but no valid 3D points were available"
                    )
                    continue

                X, Y, Z = center
                self.get_logger().info(
                    f"Detected {detection['color']} block | "
                    f"Bounding box: {detection['box']} | "
                    f"Object points: {len(detection['points_base'])} | "
                    f"Top-face points: {len(detection['top_face_points'])} | "
                    f"Top-face center in fr3_link0: "
                    f"X={X:.3f}, Y={Y:.3f}, Z={Z:.3f} m | "
                    f"Image pixel (u, v): {detection.get('center_pixel')}"
                )

        self.get_logger().info(
            f'Batch completed | XYZ: {t1-t0:.3f}s | '
            f'RGB: {t2-t1:.3f}s | Detection: {t3-t2:.3f}s | '
            f'Cloud + block processing + publish: {t4-t3:.3f}s | '
            f'Total: {t4-total_start:.3f}s'
        )
        self.get_logger().info(
            f'Processed and published estimates from {self.batch_size} frames'
        )


def main():
    rclpy.init()

    node = PerceptionNode()

    executor = MultiThreadedExecutor(num_threads=2)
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


if __name__ == '__main__':
    main()