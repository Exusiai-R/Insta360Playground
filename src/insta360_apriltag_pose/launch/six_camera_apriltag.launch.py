import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


DEFAULT_CAMERA_NAMES = ["front", "right", "back", "left", "up", "down"]


def normalize_family(value):
    text = str(value or "36h11")
    if text.startswith("tag") and len(text) > 3 and text[3].isdigit():
        return text[3:]
    return text


def load_yaml(path):
    if not path or not os.path.isfile(path):
        return {}
    with open(path, "r", encoding="utf-8") as f:
        return yaml.safe_load(f) or {}


def parse_camera_names(value):
    names = [name.strip() for name in str(value or "").split(",") if name.strip()]
    return names or list(DEFAULT_CAMERA_NAMES)


def launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory("insta360_apriltag_pose")
    tags_config = LaunchConfiguration("tags_config").perform(context)
    frames_config = LaunchConfiguration("frames_config").perform(context)
    output_namespace = LaunchConfiguration("output_namespace").perform(context)
    rig_frame = LaunchConfiguration("rig_frame").perform(context)
    dedup_window_ms = float(LaunchConfiguration("dedup_window_ms").perform(context))
    publish_tf = LaunchConfiguration("publish_tf").perform(context).lower() == "true"
    image_width = float(LaunchConfiguration("image_width").perform(context))
    image_height = float(LaunchConfiguration("image_height").perform(context))
    preview = LaunchConfiguration("preview").perform(context).lower() == "true"
    preview_topic = LaunchConfiguration("preview_topic").perform(context)
    preview_rate = float(LaunchConfiguration("preview_rate").perform(context))
    preview_tile_width = int(LaunchConfiguration("preview_tile_width").perform(context))
    preview_tile_height = int(LaunchConfiguration("preview_tile_height").perform(context))
    preview_show_window = LaunchConfiguration("preview_show_window").perform(context).lower() == "true"
    camera_names = parse_camera_names(LaunchConfiguration("camera_names").perform(context))

    tag_data = load_yaml(tags_config).get("apriltag", {}).get("ros__parameters", {})
    tag_family = normalize_family(LaunchConfiguration("tag_family").perform(context) or tag_data.get("tag_family", "36h11"))
    tag_size_text = LaunchConfiguration("tag_size").perform(context)
    tag_size = float(tag_size_text) if tag_size_text else float(tag_data.get("tag_size", 0.162))
    max_hamming = int(tag_data.get("max_hamming", 0))
    tag_ids = tag_data.get("tag_ids", [])
    detector = tag_data.get("detector", {})
    detector_parameters = {
        "threads": int(detector.get("threads", tag_data.get("detector_threads", 1))),
        "decimate": float(detector.get("decimate", tag_data.get("decimate", 2.0))),
        "blur": float(detector.get("blur", tag_data.get("blur", 0.0))),
        "refine": bool(detector.get("refine", tag_data.get("refine_edges", True))),
        "sharpening": float(detector.get("sharpening", 0.25)),
        "debug": bool(detector.get("debug", False)),
    }
    pose_estimation_method = str(tag_data.get("pose_estimation_method", ""))
    image_transport = str(tag_data.get("image_transport", "raw"))

    actions = []
    for camera in camera_names:
        image_topic = f"{output_namespace}/{camera}/image"
        info_topic = f"{output_namespace}/{camera}/camera_info"
        detections_topic = f"{output_namespace}/{camera}/tag_detections"
        actions.append(Node(
            package="apriltag_ros",
            executable="apriltag_node",
            name=f"{camera}_apriltag",
            output="screen",
            parameters=[{
                "image_transport": image_transport,
                "family": tag_family,
                "size": tag_size,
                "max_hamming": max_hamming,
                "pose_estimation_method": pose_estimation_method,
                "detector": detector_parameters,
            }],
            remappings=[
                ("image_rect", image_topic),
                ("camera_info", info_topic),
                ("detections", detections_topic),
            ],
        ))

    fuser_parameters = {
        "camera_names": camera_names,
        "frames_config": frames_config or os.path.join(pkg_share, "config", "virtual_camera_frames.yaml"),
        "output_topic": "/insta360/tags/detections",
        "rig_frame": rig_frame,
        "dedup_window_ms": dedup_window_ms,
        "publish_tf": publish_tf,
        "image_width": image_width,
        "image_height": image_height,
        "tag_size": tag_size,
        "max_hamming": max_hamming,
    }
    if tag_ids:
        fuser_parameters["tag_ids"] = [int(tag_id) for tag_id in tag_ids]

    actions.append(Node(
        package="insta360_apriltag_pose",
        executable="tag_pose_fuser",
        name="tag_pose_fuser",
        output="screen",
        parameters=[fuser_parameters],
    ))
    if preview:
        actions.append(Node(
            package="insta360_apriltag_pose",
            executable="tag_preview_node",
            name="tag_preview_node",
            output="screen",
            parameters=[{
                "camera_names": camera_names,
                "output_namespace": output_namespace,
                "output_topic": preview_topic,
                "frames_config": frames_config or os.path.join(pkg_share, "config", "virtual_camera_frames.yaml"),
                "rig_frame": rig_frame,
                "tag_size": tag_size,
                "preview_rate": preview_rate,
                "tile_width": preview_tile_width,
                "tile_height": preview_tile_height,
                "show_window": preview_show_window,
            }],
        ))
    return actions


def generate_launch_description():
    pkg_share = get_package_share_directory("insta360_apriltag_pose")
    default_tags = os.path.join(pkg_share, "config", "tags.yaml")
    default_frames = os.path.join(pkg_share, "config", "virtual_camera_frames.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("tags_config", default_value=default_tags),
        DeclareLaunchArgument("frames_config", default_value=default_frames),
        DeclareLaunchArgument("output_namespace", default_value="/virtual_camera"),
        DeclareLaunchArgument("camera_names", default_value=",".join(DEFAULT_CAMERA_NAMES)),
        DeclareLaunchArgument("tag_family", default_value=""),
        DeclareLaunchArgument("tag_size", default_value=""),
        DeclareLaunchArgument("rig_frame", default_value="insta360_virtual_rig"),
        DeclareLaunchArgument("dedup_window_ms", default_value="50.0"),
        DeclareLaunchArgument("publish_tf", default_value="true"),
        DeclareLaunchArgument("image_width", default_value="960.0"),
        DeclareLaunchArgument("image_height", default_value="960.0"),
        DeclareLaunchArgument("preview", default_value="true"),
        DeclareLaunchArgument("preview_topic", default_value="/insta360/tags/preview"),
        DeclareLaunchArgument("preview_rate", default_value="10.0"),
        DeclareLaunchArgument("preview_tile_width", default_value="480"),
        DeclareLaunchArgument("preview_tile_height", default_value="360"),
        DeclareLaunchArgument("preview_show_window", default_value="false"),
        OpaqueFunction(function=launch_setup),
    ])
