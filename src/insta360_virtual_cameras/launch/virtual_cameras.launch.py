import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    path = os.path.abspath(os.path.expanduser(LaunchConfiguration("config").perform(context)))
    if not os.path.isfile(path):
        raise RuntimeError(f"Virtual camera config not found: {path}")
    with open(path, "r", encoding="utf-8") as stream:
        data = yaml.safe_load(stream) or {}

    params = dict(data.get("virtual_cameras", {}).get("ros__parameters", {}) or {})
    options = data.get("launch", {}) or {}
    actions = [Node(
        package="insta360_virtual_cameras",
        executable="virtual_cameras",
        name="virtual_cameras",
        output="screen",
        parameters=[params],
    )]
    tuner = options.get("tuner", {}) or {}
    if bool(tuner.get("enable", False)):
        actions.append(Node(
            package="insta360_virtual_cameras",
            executable="virtual_camera_tuner.py",
            name="virtual_camera_tuner",
            output="screen",
            arguments=[
                "--host", str(tuner.get("host", "0.0.0.0")),
                "--port", str(int(tuner.get("port", 8765))),
                "--target-node", str(tuner.get("target_node", "/virtual_cameras")),
            ],
        ))
    return actions


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory("insta360_virtual_cameras"), "config", "virtual_cameras.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=default_config),
        OpaqueFunction(function=launch_setup),
    ])
