import os

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    path = os.path.abspath(os.path.expanduser(LaunchConfiguration("config").perform(context)))
    if not os.path.isfile(path):
        raise RuntimeError(f"MAVROS config not found: {path}")
    with open(path, "r", encoding="utf-8") as stream:
        data = yaml.safe_load(stream) or {}
    params = dict(data.get("mavros", {}).get("ros__parameters", {}) or {})
    return [Node(
        package="mavros",
        executable="mavros_node",
        name="mavros",
        output="log",
        parameters=[params],
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "config",
            description="YAML containing mavros.ros__parameters (normally recording.yaml)"),
        OpaqueFunction(function=launch_setup),
    ])
