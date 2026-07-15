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
        raise RuntimeError(f"Insta360 bringup config not found: {path}")
    with open(path, "r", encoding="utf-8") as stream:
        return yaml.safe_load(stream) or {}


def parameters(data, node_name):
    return dict(data.get(node_name, {}).get("ros__parameters", {}) or {})


def launch_setup(context, *args, **kwargs):
    data = load_config(LaunchConfiguration("config").perform(context))
    options = data.get("launch", {}) or {}
    decode_preview = bool(options.get("decode_preview", False))
    camera_params = parameters(data, "insta360_ros_driver")
    # Recording has no decoder subscriber; realtime does. Derive this internal
    # synchronization detail from the selected program instead of exposing it.
    camera_params.setdefault("wait_for_video_subscribers", decode_preview)
    actions = [Node(
        package="insta360_ros_driver",
        executable="insta360_ros_driver",
        name="insta360_ros_driver",
        output=str(options.get("camera_output", "log")),
        parameters=[camera_params],
    )]
    if decode_preview:
        actions.append(Node(
            package="insta360_ros_driver",
            executable="decoder",
            name="image_decoder",
            output="log",
            parameters=[parameters(data, "image_decoder")],
        ))
    if bool(options.get("equirectangular", False)):
        actions.append(Node(
            package="insta360_ros_driver",
            executable="equirectangular_cpp",
            name="equirectangular_node",
            output="screen",
            parameters=[parameters(data, "equirectangular_node")],
        ))
    return actions


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory("insta360_ros_driver"), "config", "bringup.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=default_config),
        OpaqueFunction(function=launch_setup),
    ])
