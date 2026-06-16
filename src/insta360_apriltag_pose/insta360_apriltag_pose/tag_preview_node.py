#!/usr/bin/env python3

import math
from copy import deepcopy
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from .tag_pose_fuser import (
    compose_position_orientation,
    detection_id,
    normalize_quaternion,
    quaternion_from_rotation_matrix,
    quaternion_from_rpy,
)


def load_camera_transforms(path, camera_names, rig_frame):
    transforms = {}
    if path and Path(path).is_file():
        with open(path, "r", encoding="utf-8") as f:
            data = yaml.safe_load(f) or {}
        frames = data.get("frames", data)
        rig_frame = frames.get("rig_frame", rig_frame)
        for name, cfg in frames.get("cameras", {}).items():
            translation = tuple(float(x) for x in cfg.get("translation", [0.0, 0.0, 0.0]))
            rpy = [math.radians(float(x)) for x in cfg.get("rotation_rpy_deg", [0.0, 0.0, 0.0])]
            transforms[name] = (
                translation,
                normalize_quaternion(quaternion_from_rpy(rpy[0], rpy[1], rpy[2])),
            )
    for name in camera_names:
        transforms.setdefault(name, ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)))
    return rig_frame, transforms


def estimate_tag_pose(detection, camera_info, tag_size):
    if camera_info is None or len(detection.corners) != 4:
        return None
    half = tag_size * 0.5
    object_points = np.array([
        [-half, -half, 0.0],
        [ half, -half, 0.0],
        [ half,  half, 0.0],
        [-half,  half, 0.0],
    ], dtype=np.float64)
    image_points = np.array([[corner.x, corner.y] for corner in detection.corners], dtype=np.float64)
    camera_matrix = np.array(camera_info.k, dtype=np.float64).reshape((3, 3))
    if camera_matrix[0, 0] == 0.0 or camera_matrix[1, 1] == 0.0:
        return None
    distortion = np.array(camera_info.d if camera_info.d else [0.0, 0.0, 0.0, 0.0, 0.0], dtype=np.float64)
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


def rig_spherical_angles(position):
    x, y, z = position
    radius = math.sqrt(x * x + y * y + z * z)
    if radius < 1e-9:
        return None
    horizontal = math.sqrt(x * x + z * z)
    azimuth_deg = math.degrees(math.atan2(x, z))
    elevation_deg = math.degrees(math.atan2(-y, horizontal))
    polar_deg = math.degrees(math.acos(max(-1.0, min(1.0, z / radius))))
    return radius, azimuth_deg, elevation_deg, polar_deg


class TagPreviewNode(Node):
    def __init__(self):
        super().__init__("tag_preview_node")
        self.camera_names = list(self.declare_parameter(
            "camera_names", ["front", "right", "back", "left", "up", "down"]).value)
        self.output_namespace = self.declare_parameter("output_namespace", "/virtual_camera").value.rstrip("/")
        self.output_topic = self.declare_parameter("output_topic", "/insta360/tags/preview").value
        self.frames_config = self.declare_parameter("frames_config", "").value
        self.rig_frame = self.declare_parameter("rig_frame", "insta360_virtual_rig").value
        self.tag_size = float(self.declare_parameter("tag_size", 0.162).value)
        self.preview_rate = float(self.declare_parameter("preview_rate", 10.0).value)
        self.tile_width = int(self.declare_parameter("tile_width", 480).value)
        self.tile_height = int(self.declare_parameter("tile_height", 360).value)
        self.show_window = bool(self.declare_parameter("show_window", False).value)
        self.max_detection_age_sec = float(self.declare_parameter("max_detection_age_sec", 0.5).value)

        self.rig_frame, self.transforms = load_camera_transforms(
            self.frames_config, self.camera_names, self.rig_frame)
        self.bridge = CvBridge()
        self.images = {}
        self.camera_info = {}
        self.detections = {}

        from apriltag_msgs.msg import AprilTagDetectionArray
        self.image_subscriptions = []
        self.info_subscriptions = []
        self.detection_subscriptions = []
        for name in self.camera_names:
            self.image_subscriptions.append(self.create_subscription(
                Image,
                f"{self.output_namespace}/{name}/image",
                lambda msg, camera=name: self.image_callback(msg, camera),
                qos_profile_sensor_data,
            ))
            self.info_subscriptions.append(self.create_subscription(
                CameraInfo,
                f"{self.output_namespace}/{name}/camera_info",
                lambda msg, camera=name: self.info_callback(msg, camera),
                qos_profile_sensor_data,
            ))
            self.detection_subscriptions.append(self.create_subscription(
                AprilTagDetectionArray,
                f"{self.output_namespace}/{name}/tag_detections",
                lambda msg, camera=name: self.detections_callback(msg, camera),
                10,
            ))

        self.publisher = self.create_publisher(Image, self.output_topic, 1)
        period = 1.0 / max(self.preview_rate, 0.1)
        self.timer = self.create_timer(period, self.publish_preview)
        self.get_logger().info(
            f"Publishing AprilTag preview mosaic to {self.output_topic} at {self.preview_rate:.1f} Hz")

    def image_callback(self, msg, camera_name):
        try:
            image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:
            self.get_logger().warn(f"Failed to convert {camera_name} image: {exc}")
            return
        self.images[camera_name] = (msg.header, image)

    def info_callback(self, msg, camera_name):
        self.camera_info[camera_name] = msg

    def detections_callback(self, msg, camera_name):
        self.detections[camera_name] = deepcopy(msg)

    def detection_is_fresh(self, detection_msg):
        now_ns = self.get_clock().now().nanoseconds
        msg_ns = int(detection_msg.header.stamp.sec) * 1_000_000_000 + int(detection_msg.header.stamp.nanosec)
        return (now_ns - msg_ns) <= self.max_detection_age_sec * 1_000_000_000

    def draw_detection(self, tile, detection, camera_name, scale_x, scale_y):
        corners = np.array(
            [[corner.x * scale_x, corner.y * scale_y] for corner in detection.corners],
            dtype=np.int32,
        )
        if len(corners) == 4:
            cv2.polylines(tile, [corners], True, (0, 230, 255), 2, cv2.LINE_AA)
            for idx, point in enumerate(corners):
                cv2.circle(tile, tuple(point), 4, (0, 255, 80), -1, cv2.LINE_AA)
                cv2.putText(tile, str(idx), tuple(point + np.array([4, -4])), cv2.FONT_HERSHEY_SIMPLEX,
                            0.42, (0, 255, 80), 1, cv2.LINE_AA)

        tag_id = detection_id(detection)
        centre = getattr(detection, "centre", getattr(detection, "center", None))
        label_x = int(centre.x * scale_x) if centre is not None else int(corners[0][0])
        label_y = int(centre.y * scale_y) if centre is not None else int(corners[0][1])
        if centre is not None:
            cv2.circle(tile, (label_x, label_y), 4, (255, 255, 255), -1, cv2.LINE_AA)

        lines = [f"id {tag_id}  h={getattr(detection, 'hamming', 0)}"]
        pose = estimate_tag_pose(detection, self.camera_info.get(camera_name), self.tag_size)
        if pose is not None:
            cam_position, cam_orientation = pose
            distance = math.sqrt(sum(x * x for x in cam_position))
            rig_position, _ = compose_position_orientation(self.transforms[camera_name], cam_position, cam_orientation)
            spherical = rig_spherical_angles(rig_position)
            lines.append(f"cam xyz {cam_position[0]:+.2f} {cam_position[1]:+.2f} {cam_position[2]:+.2f} m")
            lines.append(f"rig xyz {rig_position[0]:+.2f} {rig_position[1]:+.2f} {rig_position[2]:+.2f} m")
            lines.append(f"range {distance:.2f} m")
            if spherical is not None:
                _, azimuth_deg, elevation_deg, polar_deg = spherical
                lines.append(f"sph az {azimuth_deg:+.1f} el {elevation_deg:+.1f} deg")
                lines.append(f"theta {polar_deg:.1f} deg")
        else:
            lines.append("pose waiting camera_info")

        x = max(6, min(label_x + 8, tile.shape[1] - 210))
        y = max(36, min(label_y - 10, tile.shape[0] - 72))
        box_height = 18 * len(lines) + 8
        cv2.rectangle(tile, (x - 4, y - 18), (min(tile.shape[1] - 4, x + 280), y + box_height),
                      (0, 0, 0), -1)
        for i, line in enumerate(lines):
            cv2.putText(tile, line, (x, y + i * 18), cv2.FONT_HERSHEY_SIMPLEX,
                        0.48, (255, 255, 255), 1, cv2.LINE_AA)

    def make_tile(self, camera_name):
        header_image = self.images.get(camera_name)
        if header_image is None:
            tile = np.zeros((self.tile_height, self.tile_width, 3), dtype=np.uint8)
            cv2.putText(tile, f"{camera_name}: waiting image", (16, 40), cv2.FONT_HERSHEY_SIMPLEX,
                        0.7, (180, 180, 180), 2, cv2.LINE_AA)
            return tile

        _, image = header_image
        tile = cv2.resize(image, (self.tile_width, self.tile_height), interpolation=cv2.INTER_AREA)
        scale_x = self.tile_width / max(image.shape[1], 1)
        scale_y = self.tile_height / max(image.shape[0], 1)
        detection_msg = self.detections.get(camera_name)
        detection_count = 0
        if detection_msg is not None and self.detection_is_fresh(detection_msg):
            detection_count = len(detection_msg.detections)
            for detection in detection_msg.detections:
                self.draw_detection(tile, detection, camera_name, scale_x, scale_y)

        status = f"{camera_name}  tags:{detection_count}"
        cv2.rectangle(tile, (0, 0), (tile.shape[1], 28), (0, 0, 0), -1)
        cv2.putText(tile, status, (8, 20), cv2.FONT_HERSHEY_SIMPLEX,
                    0.58, (255, 255, 255), 1, cv2.LINE_AA)
        return tile

    def publish_preview(self):
        if not rclpy.ok():
            return
        tiles = [self.make_tile(name) for name in self.camera_names]
        while len(tiles) < 6:
            tiles.append(np.zeros((self.tile_height, self.tile_width, 3), dtype=np.uint8))
        rows = [
            np.hstack(tiles[0:3]),
            np.hstack(tiles[3:6]),
        ]
        mosaic = np.vstack(rows)
        header = self.images.get(self.camera_names[0], (None, None))[0]
        msg = self.bridge.cv2_to_imgmsg(mosaic, encoding="bgr8")
        if header is not None:
            msg.header.stamp = header.stamp
        else:
            msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.rig_frame
        try:
            self.publisher.publish(msg)
        except Exception:
            return
        if self.show_window:
            cv2.imshow("Insta360 AprilTag Preview", mosaic)
            cv2.waitKey(1)


def main():
    rclpy.init()
    node = TagPreviewNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node.show_window:
            cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
