#!/usr/bin/env python3

from __future__ import annotations

import os
import sys
from pathlib import Path

import cv2
import numpy as np
import rclpy
import torch
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, Vector3
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import (HistoryPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from student_manipulation_msgs.msg import ObjectArray, ObjectEstimate
from tf2_ros import Buffer, TransformListener

TRAINING_DIR = Path(__file__).resolve().parent.parent / "isaac_sim" / "training"
sys.path.insert(0, str(TRAINING_DIR))

from fast_gdrnpp import FastGDRNPP, rot6d_to_matrix

COLOR_RANGES = {
    "red": [(np.array([0, 100, 60]), np.array([10, 255, 255])),
            (np.array([170, 100, 60]), np.array([180, 255, 255]))],
    "green": [(np.array([38, 70, 50]), np.array([90, 255, 255]))],
    "blue": [(np.array([90, 100, 50]), np.array([135, 255, 255]))],
}


class ModelPerceptionNode(Node):

    def __init__(self):
        sim = os.environ.get("LAB_MODE", "sim") == "sim"
        super().__init__(
            "model_perception",
            parameter_overrides=[Parameter("use_sim_time", value=sim)],
        )

        self.bridge = CvBridge()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.camera_info = None
        self.image = None
        self.points = None
        self.processing = False

        self.declare_parameter("image_topic", "/zed_x_mini/rgbd/image")
        self.declare_parameter("points_topic", "/zed_x_mini/rgbd/points")
        self.declare_parameter("camera_info_topic", "/zed_x_mini/rgbd/camera_info")
        self.declare_parameter("output_topic", "/perception/objects")
        self.declare_parameter("target_frame", "fr3_link0")
        self.declare_parameter("table_z", 0.0)
        self.declare_parameter("model_checkpoint", str(TRAINING_DIR / "fast_gdrnpp_5000.pt"))
        self.declare_parameter("variant", "pico")
        self.declare_parameter("cube_size", 0.045)
        self.declare_parameter("drawer_size_x", 0.195)
        self.declare_parameter("drawer_size_y", 0.225)
        self.declare_parameter("drawer_size_z", 0.195)
        self.declare_parameter("min_cluster_points", 800)
        self.declare_parameter("cube_max_size", 0.09)
        self.declare_parameter("drawer_min_size", 0.12)

        self.device = "cuda" if torch.cuda.is_available() else "cpu"
        checkpoint = torch.load(
            self.get_parameter("model_checkpoint").value, map_location=self.device
        )
        state = checkpoint["model"] if isinstance(checkpoint, dict) and "model" in checkpoint else checkpoint
        self.model = FastGDRNPP(variant=self.get_parameter("variant").value)
        self.model.load_state_dict(state)
        self.model.to(self.device).eval()
        self.mean = torch.tensor([0.485, 0.456, 0.406], device=self.device).view(1, 3, 1, 1)
        self.std = torch.tensor([0.229, 0.224, 0.225], device=self.device).view(1, 3, 1, 1)

        self.publisher = self.create_publisher(
            ObjectArray, self.get_parameter("output_topic").value, 10
        )
        self.create_subscription(
            Image, self.get_parameter("image_topic").value, self.on_image,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            PointCloud2, self.get_parameter("points_topic").value, self.on_points,
            QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                history=HistoryPolicy.KEEP_LAST,
                depth=10,
            ),
        )
        self.create_subscription(
            CameraInfo, self.get_parameter("camera_info_topic").value,
            self.on_camera_info, qos_profile_sensor_data,
        )

    def on_camera_info(self, msg):
        self.camera_info = msg

    def on_image(self, msg):
        self.image = msg
        self.try_process()

    def on_points(self, msg):
        self.points = msg
        self.try_process()

    def try_process(self):
        if self.processing or self.camera_info is None:
            return
        if self.image is None or self.points is None:
            return
        if self.image.header.stamp.sec != self.points.header.stamp.sec:
            return
        image, points = self.image, self.points
        self.image = None
        self.points = None
        self.processing = True
        try:
            self.process(image, points)
        except Exception as exc:
            self.get_logger().warning(f"processing failed: {exc}")
        finally:
            self.processing = False

    def transform_to_target(self, cloud):
        target = self.get_parameter("target_frame").value
        try:
            transform = self.tf_buffer.lookup_transform(
                target,
                cloud.header.frame_id,
                rclpy.time.Time.from_msg(cloud.header.stamp),
                timeout=Duration(seconds=1.0),
            )
        except Exception:
            transform = self.tf_buffer.lookup_transform(
                target,
                cloud.header.frame_id,
                rclpy.time.Time(),
                timeout=Duration(seconds=1.0),
            )
        tr = transform.transform.translation
        q = transform.transform.rotation
        matrix = np.eye(4, dtype=np.float64)
        matrix[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
        matrix[:3, 3] = [tr.x, tr.y, tr.z]
        return matrix

    def crop(self, image, center_x, center_y, size):
        side = int(round(size))
        x0 = int(round(center_x - side / 2.0))
        y0 = int(round(center_y - side / 2.0))
        canvas = np.zeros((side, side, 3), dtype=np.uint8)
        src_x0 = max(0, x0)
        src_y0 = max(0, y0)
        src_x1 = min(image.shape[1], x0 + side)
        src_y1 = min(image.shape[0], y0 + side)
        if src_x1 > src_x0 and src_y1 > src_y0:
            canvas[src_y0 - y0:src_y1 - y0, src_x0 - x0:src_x1 - x0] = image[
                src_y0:src_y1, src_x0:src_x1
            ]
        resized = cv2.resize(canvas, (256, 256), interpolation=cv2.INTER_LINEAR)
        rgb = cv2.cvtColor(resized, cv2.COLOR_BGR2RGB)
        return torch.from_numpy(rgb).permute(2, 0, 1).float() / 255.0

    def cube_color(self, image, center_x, center_y, size):
        side = int(round(size))
        x0 = max(0, int(round(center_x - side / 2.0)))
        y0 = max(0, int(round(center_y - side / 2.0)))
        x1 = min(image.shape[1], x0 + side)
        y1 = min(image.shape[0], y0 + side)
        if x1 <= x0 or y1 <= y0:
            return "cube"
        hsv = cv2.cvtColor(image[y0:y1, x0:x1], cv2.COLOR_BGR2HSV)
        counts = {}
        for name, ranges in COLOR_RANGES.items():
            mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
            for lower, upper in ranges:
                mask = cv2.bitwise_or(mask, cv2.inRange(hsv, lower, upper))
            counts[name] = int(cv2.countNonZero(mask))
        name, count = max(counts.items(), key=lambda item: item[1])
        return name if count >= 25 else "cube"

    def estimate_cubes(self, image, boxes, matrix, intrinsics, stamp):
        if not boxes:
            return []
        crops = [
            self.crop(image, box["center_x"], box["center_y"], box["size"])
            for box in boxes
        ]
        batch = torch.stack(crops).to(self.device)
        batch = (batch - self.mean) / self.std
        with torch.no_grad():
            output = self.model(batch)
        rot6 = output["rot_6d"].cpu().numpy()
        trans = output["trans"].cpu().numpy()
        fx, fy = intrinsics[0, 0], intrinsics[1, 1]
        cx, cy = intrinsics[0, 2], intrinsics[1, 2]
        objects = []
        for i, box in enumerate(boxes):
            u = trans[i, 0] * box["size"] + box["center_x"]
            v = trans[i, 1] * box["size"] + box["center_y"]
            z = trans[i, 2] * box["size"] / fx
            camera_xyz = np.array([
                (u - cx) * z / fx,
                (v - cy) * z / fy,
                z,
            ])
            position = matrix[:3, :3] @ camera_xyz + matrix[:3, 3]
            rotation = rot6d_to_matrix(torch.from_numpy(rot6[i:i + 1]))[0].numpy()
            rotation = matrix[:3, :3] @ rotation
            quat = Rotation.from_matrix(rotation).as_quat()
            size = float(self.get_parameter("cube_size").value)
            if "position" in box:
                position = box["position"].copy()
                if box.get("max_z", 1.0) < 0.08:
                    position[2] = (float(self.get_parameter("table_z").value)
                                   + size / 2.0)
            pose = PoseStamped()
            pose.header.frame_id = self.get_parameter("target_frame").value
            pose.header.stamp = stamp
            pose.pose.position.x = float(position[0])
            pose.pose.position.y = float(position[1])
            pose.pose.position.z = float(position[2])
            pose.pose.orientation.x = float(quat[0])
            pose.pose.orientation.y = float(quat[1])
            pose.pose.orientation.z = float(quat[2])
            pose.pose.orientation.w = float(quat[3])
            obj = ObjectEstimate()
            obj.id = f"cube_{i}"
            obj.label = box.get("color", "cube")
            obj.pose = pose
            obj.size = Vector3(x=size, y=size, z=size)
            obj.kind = ObjectArray.CUBE
            obj.confidence = 1.0
            objects.append(obj)
        return objects

    def estimate_drawer(self, points, matrix, stamp):
        candidates = []
        for component in points:
            extent = np.ptp(component, axis=0)
            if float(extent.max()) >= float(self.get_parameter("drawer_min_size").value):
                candidates.append(component)
        if not candidates:
            return None
        points = min(candidates, key=lambda item: float(item[:, 2].min()))
        rect = cv2.minAreaRect(points[:, :2].astype(np.float32))
        center = rect[0]
        yaw = np.deg2rad(rect[2])
        quat = Rotation.from_euler("z", yaw).as_quat()
        pose = PoseStamped()
        pose.header.frame_id = self.get_parameter("target_frame").value
        pose.header.stamp = stamp
        pose.pose.position.x = float(center[0])
        pose.pose.position.y = float(center[1])
        pose.pose.position.z = float(self.get_parameter("table_z").value)
        pose.pose.orientation.x = float(quat[0])
        pose.pose.orientation.y = float(quat[1])
        pose.pose.orientation.z = float(quat[2])
        pose.pose.orientation.w = float(quat[3])
        obj = ObjectEstimate()
        obj.id = "drawer"
        obj.label = "drawer"
        obj.pose = pose
        obj.size = Vector3(
            x=float(self.get_parameter("drawer_size_x").value),
            y=float(self.get_parameter("drawer_size_y").value),
            z=float(self.get_parameter("drawer_size_z").value),
        )
        obj.kind = ObjectArray.DRAWER
        obj.confidence = 1.0
        return obj

    def process(self, image_msg, cloud_msg):
        image = self.bridge.imgmsg_to_cv2(image_msg, desired_encoding="bgr8")
        h, w = cloud_msg.height, cloud_msg.width
        if image.shape[:2] != (h, w):
            return
        if cloud_msg.point_step != 16:
            return
        xyz = np.ndarray(
            shape=(h, w, 3),
            dtype=np.float32,
            buffer=cloud_msg.data,
            strides=(cloud_msg.row_step, cloud_msg.point_step, 4),
        )
        matrix = self.transform_to_target(cloud_msg)
        xyz_camera = xyz
        valid = np.isfinite(xyz_camera).all(axis=-1) & (xyz_camera[..., 2] > 0)
        base = xyz_camera[valid].astype(np.float64) @ matrix[:3, :3].T + matrix[:3, 3]
        points_base = np.full((h, w, 3), np.nan, dtype=np.float32)
        points_base[valid] = base.astype(np.float32)
        table_z = float(self.get_parameter("table_z").value)
        candidate = (
            valid
            & (points_base[..., 2] > table_z + 0.015)
            & (points_base[..., 0] > 0.2)
            & (points_base[..., 0] < 1.2)
            & (np.abs(points_base[..., 1]) < 0.8)
        )
        count, labels, stats, _ = cv2.connectedComponentsWithStats(
            candidate.astype(np.uint8), connectivity=8
        )
        cube_boxes = []
        drawer_points = []
        min_points = int(self.get_parameter("min_cluster_points").value)
        cube_max = float(self.get_parameter("cube_max_size").value)
        for index in range(1, count):
            x, y, width, height, area = stats[index]
            if area < min_points:
                continue
            ys, xs = np.where(labels == index)
            cluster = points_base[ys, xs]
            extent = np.ptp(cluster, axis=0)
            if float(extent.max()) < 0.02:
                continue
            if float(extent.max()) >= float(self.get_parameter("drawer_min_size").value):
                if float(cluster[:, 2].max()) < 0.25:
                    drawer_points.append(cluster)
                continue
            if float(extent.max()) > cube_max:
                continue
            if float(cluster[:, 2].max()) > 0.20:
                continue
            size = max(width, height) * 1.5 + 8.0
            center_x = x + width / 2.0
            center_y = y + height / 2.0
            center = (cluster.min(axis=0) + cluster.max(axis=0)) / 2.0
            cube_boxes.append({
                "center_x": center_x,
                "center_y": center_y,
                "size": size,
                "color": self.cube_color(image, center_x, center_y, size),
                "position": center,
                "max_z": float(cluster[:, 2].max()),
            })
        intrinsics = np.asarray(self.camera_info.k, dtype=np.float64).reshape(3, 3)
        objects = self.estimate_cubes(image, cube_boxes, matrix, intrinsics, image_msg.header.stamp)
        drawer = self.estimate_drawer(drawer_points, matrix, image_msg.header.stamp)
        if drawer is not None:
            objects.append(drawer)
        message = ObjectArray()
        message.objects = objects
        self.publisher.publish(message)
        self.get_logger().info(
            f"published {len(objects)} objects: {len(cube_boxes)} cubes, "
            f"{1 if drawer is not None else 0} drawer"
        )


def main():
    rclpy.init()
    node = ModelPerceptionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
