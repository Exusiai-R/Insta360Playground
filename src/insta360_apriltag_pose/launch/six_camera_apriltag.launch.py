import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def load_config(path):
    path = os.path.abspath(os.path.expanduser(path))
    if not os.path.isfile(path):
        raise RuntimeError(f"AprilTag config not found: {path}")
    with open(path, "r", encoding="utf-8") as stream:
        return yaml.safe_load(stream) or {}, path


def node_parameters(data, name):
    return dict(data.get(name, {}).get("ros__parameters", {}) or {})


def launch_setup(context, *args, **kwargs):
    data, config_path = load_config(LaunchConfiguration("config").perform(context))
    pipeline = data.get("pipeline", {}) or {}
    cameras = list(pipeline.get("camera_names", ["front", "right", "back", "left", "up", "down"]))
    namespace = str(pipeline.get("output_namespace", "/virtual_camera")).rstrip("/")
    frames_config = os.path.expanduser(str(pipeline.get("frames_config", "virtual_camera_frames.yaml")))
    if not os.path.isabs(frames_config):
        source_relative_path = os.path.join(os.path.dirname(config_path), frames_config)
        if os.path.isfile(source_relative_path):
            frames_config = source_relative_path
        else:
            packaged_path = os.path.join(
                get_package_share_directory("insta360_apriltag_pose"), "config", frames_config)
            frames_config = packaged_path

    detector_params = node_parameters(data, "apriltag")
    tag_size = float(detector_params.get("size", 0.162))
    max_hamming = int(detector_params.get("max_hamming", 0))
    tag_ids = [int(value) for value in node_parameters(data, "tag_pose_fuser").get("tag_ids", [])]

    actions = []
    for camera in cameras:
        actions.append(Node(
            package="apriltag_ros",
            executable="apriltag_node",
            name=f"{camera}_apriltag",
            output="screen",
            parameters=[detector_params],
            remappings=[
                ("image_rect", f"{namespace}/{camera}/image"),
                ("camera_info", f"{namespace}/{camera}/camera_info"),
                ("detections", f"{namespace}/{camera}/tag_detections"),
            ],
        ))

    fuser_params = node_parameters(data, "tag_pose_fuser")
    fuser_params.pop("tag_ids", None)
    fuser_params.update({
        "camera_names": cameras,
        "frames_config": frames_config,
        "tag_size": tag_size,
        "max_hamming": max_hamming,
    })
    if tag_ids:
        fuser_params["tag_ids"] = tag_ids
    actions.append(Node(
        package="insta360_apriltag_pose",
        executable="tag_pose_fuser",
        name="tag_pose_fuser",
        output="screen",
        parameters=[fuser_params],
    ))

    if bool(pipeline.get("preview_enable", True)):
        preview_params = node_parameters(data, "tag_preview_node")
        preview_params.update({
            "camera_names": cameras,
            "output_namespace": namespace,
            "frames_config": frames_config,
            "rig_frame": fuser_params.get("rig_frame", "insta360_virtual_rig"),
            "tag_size": tag_size,
        })
        actions.append(Node(
            package="insta360_apriltag_pose",
            executable="tag_preview_node",
            name="tag_preview_node",
            output="screen",
            parameters=[preview_params],
        ))
    return actions


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory("insta360_apriltag_pose"), "config", "apriltag_pose.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=default_config),
        OpaqueFunction(function=launch_setup),
    ])
