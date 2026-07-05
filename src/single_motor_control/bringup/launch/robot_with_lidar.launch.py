#!/usr/bin/env python3
import os
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, LifecycleNode
from launch_ros.substitutions import FindPackageShare


def _single_instance_guard(context):
    # The robot admits exactly ONE bringup at a time: a second launch
    # corrupts the lidar serial stream (checksum errors), fights the active
    # controller_manager, and can crash Cartographer — three runs were lost
    # to this on 2026-07-04. Also enforces the client rule that Cartographer
    # mapping and localization modes are mutually exclusive (both bringups
    # include this file).
    pattern = ("ros2_control_node --ros-args"
               "|ydlidar_ros2_driver_node --ros"
               "|cartographer_node -configuration")
    result = subprocess.run(["pgrep", "-f", pattern],
                            capture_output=True, text=True)
    if result.stdout.strip():
        raise RuntimeError(
            "Another robot bringup is already running (PIDs: "
            + ", ".join(result.stdout.split())
            + "). Stop it first (Ctrl-C in its terminal) — only one launch "
              "may own the robot at a time.")
    return []


def generate_launch_description():
    # --- Args (STM32) ---
    device = LaunchConfiguration("device")
    baud_rate = LaunchConfiguration("baud_rate")

    declare_device = DeclareLaunchArgument(
        "device",
        default_value="/dev/serial/by-id/usb-STMicroelectronics_STM32_Virtual_ComPort_3866345A3433-if00",
    )
    declare_baud = DeclareLaunchArgument("baud_rate", default_value="115200")

    # --- Arg (LiDAR params) ---
    # Use a distinct name so it cannot be shadowed by the nav2 "params_file" arg
    # declared in any parent launch file (which defaults to nav2_params.yaml and
    # has no baudrate entry, causing the driver to fall back to its 230400 default).
    lidar_params_file = LaunchConfiguration("lidar_params_file")
    yd_share = get_package_share_directory("ydlidar_ros2_driver")
    declare_params = DeclareLaunchArgument(
        "lidar_params_file",
        default_value=os.path.join(yd_share, "params", "S2.yaml"),
        description="Path to YDLidar S2 params file",
    )

    # --- Optional RViz (OFF by default) ---
    launch_rviz = LaunchConfiguration("launch_rviz")
    declare_launch_rviz = DeclareLaunchArgument(
        "launch_rviz",
        default_value="false",
        description="Launch RViz2 from this launch file (default: false)",
    )

    # --- Include robot bringup (controllers + robot_state_publisher) ---
    diffbot_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("single_motor_control"), "launch", "diffbot.launch.py"]
            )
        ),
        launch_arguments={"device": device, "baud_rate": baud_rate}.items(),
    )

    driver_node = LifecycleNode(
        package="ydlidar_ros2_driver",
        executable="ydlidar_ros2_driver_node",
        name="ydlidar_ros2_driver_node",
        output="screen",
        emulate_tty=True,
        parameters=[lidar_params_file],
        namespace="/",
    )

    # /scan -> /scan_filtered: range clip + shadow (grazing-incidence) filter.
    # The Nav2 costmap obstacle layers consume /scan_filtered so corridor
    # mouths aren't sealed by grazing-angle phantom marks; Cartographer and
    # RViz keep consuming the raw /scan.
    scan_filter_node = Node(
        package="laser_filters",
        executable="scan_to_scan_filter_chain",
        name="scan_to_scan_filter_chain",
        output="screen",
        parameters=[PathJoinSubstitution([FindPackageShare("single_motor_control"),
                                          "config", "scan_filter.yaml"])],
        remappings=[("scan", "/scan"), ("scan_filtered", "/scan_filtered")],
    )

    # (kept available, but only starts if launch_rviz:=true)
    sm_share = get_package_share_directory("single_motor_control")
    rviz_config_file = os.path.join(sm_share, "rviz", "ydlidar_fixed_qos.rviz")
    rviz2_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", rviz_config_file],
        output="screen",
        condition=IfCondition(launch_rviz),
    )

    return LaunchDescription(
        [
            OpaqueFunction(function=_single_instance_guard),
            declare_device,
            declare_baud,
            declare_params,
            declare_launch_rviz,  # RViz flag
            diffbot_launch,
            driver_node,
            scan_filter_node,
            rviz2_node,           # will NOT run unless launch_rviz:=true
        ]
    )
