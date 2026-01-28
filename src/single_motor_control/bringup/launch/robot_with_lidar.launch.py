#!/usr/bin/env python3
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, LifecycleNode
from launch_ros.substitutions import FindPackageShare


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
    params_file = LaunchConfiguration("params_file")
    yd_share = get_package_share_directory("ydlidar_ros2_driver")
    declare_params = DeclareLaunchArgument(
        "params_file",
        default_value=os.path.join(yd_share, "params", "X3.yaml"),
        description="Path to YDLidar X3 params file",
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
        parameters=[params_file],
        namespace="/",
    )

    # --- RViz config (Best Effort QoS config you saved) ---
    sm_share = get_package_share_directory("single_motor_control")
    rviz_config_file = os.path.join(sm_share, "rviz", "ydlidar_fixed_qos.rviz")

    rviz2_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", rviz_config_file],
        output="screen",
    )

    scan_filter = Node(
        package='laser_filters',
        executable='scan_to_scan_filter_chain',
        name='scan_to_scan_filter_chain',
        output='screen',
        parameters=[PathJoinSubstitution([
            FindPackageShare('single_motor_control'),
            'bringup', 'config', 'scan_filter.yaml'
        ])],
        remappings=[
            ('scan', '/scan'),
            ('scan_filtered', '/scan_filtered'),
        ]
    )


    return LaunchDescription([
        declare_device,
        declare_baud,
        declare_params,
        diffbot_launch,
        driver_node,
        rviz2_node,
        scan_filter
    ])
