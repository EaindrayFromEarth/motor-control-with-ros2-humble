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
            "carto_config_dir",
            default_value=os.path.join(pkg, "config"),
        ),
        DeclareLaunchArgument(
            "carto_config_basename",
            default_value="carto.lua",
        ),
        # SLAM front+back end: consumes /scan and /odom, publishes map→odom TF.
        Node(
            package="cartographer_ros",
            executable="cartographer_node",
            name="cartographer_node",
            output="screen",
            parameters=[{"use_sim_time": False}],
            arguments=[
                "-configuration_directory", LaunchConfiguration("carto_config_dir"),
                "-configuration_basename", LaunchConfiguration("carto_config_basename"),
            ],
        ),
        # Renders submaps into a nav_msgs/OccupancyGrid on /map (1 Hz,
        # transient-local). Unknown cells are -1, so explore_lite's PATH A
        # (raw /map) works the same as with slam_toolbox. There is no
        # /map_updates topic; the full 1 Hz /map drives frontier refresh.
        Node(
            package="cartographer_ros",
            executable="cartographer_occupancy_grid_node",
            name="cartographer_occupancy_grid_node",
            output="screen",
            parameters=[{"use_sim_time": False}],
            arguments=["-resolution", "0.05", "-publish_period_sec", "1.0"],
        ),
    ])
