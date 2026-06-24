#!/usr/bin/env python3
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg = get_package_share_directory("single_motor_control")

    return LaunchDescription([
        DeclareLaunchArgument(
            "slam_params_file",
            default_value=os.path.join(pkg, "config", "slam_params.yaml"),
        ),
        Node(
            package="slam_toolbox",
            executable="async_slam_toolbox_node",
            name="slam_toolbox",
            output="screen",
            parameters=[
                LaunchConfiguration("slam_params_file"),
                {"use_sim_time": False},
            ],
        ),
    ])
