#!/usr/bin/env python3

import math
from copy import deepcopy
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo
from tf2_ros import TransformBroadcaster


def quaternion_from_rpy(roll, pitch, yaw):
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def quaternion_multiply(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def quaternion_rotate(q, v):
    qv = (v[0], v[1], v[2], 0.0)
    qi = (-q[0], -q[1], -q[2], q[3])
    return quaternion_multiply(quaternion_multiply(q, qv), qi)[:3]


def normalize_quaternion(q):
    norm = math.sqrt(sum(x * x for x in q))
    if norm < 1e-12:
        return (0.0, 0.0, 0.0, 1.0)
    return tuple(x / norm for x in q)


def quaternion_from_rotation_matrix(matrix):
    m = matrix
    trace = float(m[0, 0] + m[1, 1] + m[2, 2])
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        return normalize_quaternion((
            (m[2, 1] - m[1, 2]) / s,
            (m[0, 2] - m[2, 0]) / s,
            (m[1, 0] - m[0, 1]) / s,
            0.25 * s,
        ))
    if m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + float(m[0, 0] - m[1, 1] - m[2, 2])) * 2.0
        return normalize_quaternion((
            0.25 * s,
            (m[0, 1] + m[1, 0]) / s,
            (m[0, 2] + m[2, 0]) / s,
            (m[2, 1] - m[1, 2]) / s,
        ))
    if m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + float(m[1, 1] - m[0, 0] - m[2, 2])) * 2.0
        return normalize_quaternion((
            (m[0, 1] + m[1, 0]) / s,
            0.25 * s,
            (m[1, 2] + m[2, 1]) / s,
            (m[0, 2] - m[2, 0]) / s,
        ))
    s = math.sqrt(1.0 + float(m[2, 2] - m[0, 0] - m[1, 1])) * 2.0
    return normalize_quaternion((
        (m[0, 2] + m[2, 0]) / s,
        (m[1, 2] + m[2, 1]) / s,
        0.25 * s,
        (m[1, 0] - m[0, 1]) / s,
    ))


def compose_position_orientation(parent_transform, child_position, child_orientation):
    t_parent, q_parent = parent_transform
    rotated = quaternion_rotate(q_parent, child_position)
    out_position = (
        t_parent[0] + rotated[0],
        t_parent[1] + rotated[1],
        t_parent[2] + rotated[2],
    )
    out_orientation = normalize_quaternion(quaternion_multiply(q_parent, child_orientation))
    return out_position, out_orientation


def stamp_to_nanoseconds(stamp):
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def detection_id(detection):
    value = getattr(detection, "id", -1)
    if isinstance(value, (list, tuple)):
        return int(value[0]) if value else -1
    return int(value)


def detection_center_score(detection, image_width, image_height):
    if hasattr(detection, "center"):
        c = detection.center
    elif hasattr(detection, "centre"):
        c = detection.centre
    else:
        return 0.0
    dx = float(c.x) - image_width * 0.5
    dy = float(c.y) - image_height * 0.5
    return -(dx * dx + dy * dy)


class TagPoseFuser(Node):
    def __init__(self):
        super().__init__("tag_pose_fuser")
        self.camera_names = list(self.declare_parameter(
            "camera_names", ["front", "right", "back", "left", "up", "down"]).value)
        self.frames_config = self.declare_parameter("frames_config", "").value
        self.output_topic = self.declare_parameter("output_topic", "/insta360/tags/detections").value
        self.rig_frame = self.declare_parameter("rig_frame", "insta360_virtual_rig").value
        self.dedup_window_ms = float(self.declare_parameter("dedup_window_ms", 50.0).value)
        self.publish_tf = bool(self.declare_parameter("publish_tf", True).value)
        self.image_width = float(self.declare_parameter("image_width", 960.0).value)
        self.image_height = float(self.declare_parameter("image_height", 960.0).value)
        self.tag_size = float(self.declare_parameter("tag_size", 0.162).value)
        self.tag_ids = [int(x) for x in self.declare_parameter("tag_ids", []).value]
        self.max_hamming = int(self.declare_parameter("max_hamming", 0).value)

        self.transforms = self.load_transforms(self.frames_config)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.camera_info = {}

        from apriltag_msgs.msg import AprilTagDetectionArray
        self.array_type = AprilTagDetectionArray
        self.publisher = self.create_publisher(AprilTagDetectionArray, self.output_topic, 10)
        self.detection_subscriptions = []
        self.info_subscriptions = []
        for name in self.camera_names:
            topic = f"/virtual_camera/{name}/tag_detections"
            self.detection_subscriptions.append(self.create_subscription(
                AprilTagDetectionArray,
                topic,
                lambda msg, camera=name: self.detections_callback(msg, camera),
                10,
            ))
            self.info_subscriptions.append(self.create_subscription(
                CameraInfo,
                f"/virtual_camera/{name}/camera_info",
                lambda msg, camera=name: self.camera_info_callback(msg, camera),
                qos_profile_sensor_data,
            ))

        self.pending = {}
        self.get_logger().info(
            f"Fusing AprilTag detections from {len(self.camera_names)} cameras into {self.output_topic}")

    def camera_info_callback(self, msg, camera_name):
        self.camera_info[camera_name] = msg

    def load_transforms(self, path):
        transforms = {}
        if path and Path(path).is_file():
            with open(path, "r", encoding="utf-8") as f:
                data = yaml.safe_load(f) or {}
            frames = data.get("frames", data)
            self.rig_frame = frames.get("rig_frame", self.rig_frame)
            cameras = frames.get("cameras", {})
            for name, cfg in cameras.items():
                translation = cfg.get("translation", [0.0, 0.0, 0.0])
                rpy = [math.radians(float(x)) for x in cfg.get("rotation_rpy_deg", [0.0, 0.0, 0.0])]
                transforms[name] = (
                    tuple(float(x) for x in translation),
                    normalize_quaternion(quaternion_from_rpy(rpy[0], rpy[1], rpy[2])),
                    cfg.get("frame_id", f"virtual_camera_{name}"),
                )
        for name in self.camera_names:
            transforms.setdefault(name, ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0), f"virtual_camera_{name}"))
        return transforms

    def estimate_camera_pose(self, detection, camera_name):
        info = self.camera_info.get(camera_name)
        if info is None or len(detection.corners) != 4:
            return None

        half = self.tag_size * 0.5
        object_points = np.array([
            [-half, -half, 0.0],
            [ half, -half, 0.0],
            [ half,  half, 0.0],
            [-half,  half, 0.0],
        ], dtype=np.float64)
        image_points = np.array([[corner.x, corner.y] for corner in detection.corners], dtype=np.float64)
        camera_matrix = np.array(info.k, dtype=np.float64).reshape((3, 3))
        if camera_matrix[0, 0] == 0.0 or camera_matrix[1, 1] == 0.0:
            return None
        distortion = np.array(info.d if info.d else [0.0, 0.0, 0.0, 0.0, 0.0], dtype=np.float64)

        ok, rvec, tvec = cv2.solvePnP(
            object_points,
            image_points,
            camera_matrix,
            distortion,
            flags=cv2.SOLVEPNP_ITERATIVE,
        )
        if not ok:
            return None

        rotation_matrix, _ = cv2.Rodrigues(rvec)
        position = tuple(float(x) for x in tvec.reshape(3))
        orientation = quaternion_from_rotation_matrix(rotation_matrix)
        if not all(math.isfinite(x) for x in position + orientation):
            return None
        return position, orientation

    def detections_callback(self, msg, camera_name):
        if not msg.detections:
            return
        stamp_ns = stamp_to_nanoseconds(msg.header.stamp)
        window_ns = int(self.dedup_window_ms * 1_000_000.0)
        bucket = stamp_ns // max(window_ns, 1)

        for detection in msg.detections:
            tag_id = detection_id(detection)
            if self.tag_ids and tag_id not in self.tag_ids:
                continue
            if hasattr(detection, "hamming") and int(detection.hamming) > self.max_hamming:
                continue
            transform = self.transforms.get(camera_name)
            if transform is None:
                continue
            pose = self.estimate_camera_pose(detection, camera_name)
            if pose is None:
                continue
            camera_position, camera_orientation = pose
            position, orientation = compose_position_orientation(
                (transform[0], transform[1]), camera_position, camera_orientation)
            fused_detection = deepcopy(detection)
            score = detection_center_score(detection, self.image_width, self.image_height)
            key = (bucket, tag_id)
            previous = self.pending.get(key)
            if (
                previous is None or
                score > previous["score"] or
                (score == previous["score"] and stamp_ns > previous["stamp_ns"])
            ):
                self.pending[key] = {
                    "stamp_ns": stamp_ns,
                    "stamp": msg.header.stamp,
                    "score": score,
                    "detection": fused_detection,
                    "position": position,
                    "orientation": orientation,
                    "tag_id": tag_id,
                }

        self.publish_bucket(bucket)
        self.prune_old(bucket)

    def publish_bucket(self, bucket):
        detections = [entry for key, entry in self.pending.items() if key[0] == bucket]
        if not detections:
            return
        msg = self.array_type()
        msg.header.frame_id = self.rig_frame
        msg.header.stamp = max(detections, key=lambda item: item["stamp_ns"])["stamp"]
        msg.detections = [entry["detection"] for entry in detections]
        self.publisher.publish(msg)
        if self.publish_tf:
            for entry in detections:
                self.publish_tag_tf(entry, msg.header.stamp)

    def publish_tag_tf(self, entry, stamp):
        transform = TransformStamped()
        transform.header.frame_id = self.rig_frame
        transform.header.stamp = stamp
        transform.child_frame_id = f"tag_{entry['tag_id']}"
        transform.transform.translation.x = float(entry["position"][0])
        transform.transform.translation.y = float(entry["position"][1])
        transform.transform.translation.z = float(entry["position"][2])
        transform.transform.rotation.x = float(entry["orientation"][0])
        transform.transform.rotation.y = float(entry["orientation"][1])
        transform.transform.rotation.z = float(entry["orientation"][2])
        transform.transform.rotation.w = float(entry["orientation"][3])
        self.tf_broadcaster.sendTransform(transform)

    def prune_old(self, current_bucket):
        old_keys = [key for key in self.pending if key[0] < current_bucket - 2]
        for key in old_keys:
            del self.pending[key]


def main():
    rclpy.init()
    node = TagPoseFuser()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
