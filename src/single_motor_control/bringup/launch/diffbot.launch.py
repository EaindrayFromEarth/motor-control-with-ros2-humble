# single_motor_control/bringup/launch/diffbot.launch.py
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import (
    LaunchConfiguration, Command, FindExecutable, PathJoinSubstitution
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    pkg = "single_motor_control"

    declare_device = DeclareLaunchArgument("device",default_value="/dev/serial/by-id/usb-STMicroelectronics_STM32_Virtual_ComPort_3866345A3433-if00" )
    declare_baud   = DeclareLaunchArgument("baud_rate", default_value="115200")
    device = LaunchConfiguration("device")
    baud   = LaunchConfiguration("baud_rate")

    # Xacro → robot_description
    xacro_file = PathJoinSubstitution([FindPackageShare(pkg), "urdf", "diffbot.urdf.xacro"])
    robot_description_content = Command([
        PathJoinSubstitution([FindExecutable(name="xacro")]), " ", xacro_file,
        " ", "device:=", device, " ", "baud_rate:=", baud
    ])
    robot_description = {
        "robot_description": ParameterValue(robot_description_content, value_type=str)
    }
    controllers_yaml = PathJoinSubstitution(
        [FindPackageShare(pkg), "config", "diffbot_controllers.yaml"]
    )
    ekf_yaml = PathJoinSubstitution(
        [FindPackageShare(pkg), "config", "ekf.yaml"]
    )

    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[robot_description, controllers_yaml],
        output="screen",
        remappings=[
            ("/diffbot_base_controller/odom", "/wheel/odom"),
            ("/diffbot_base_controller/cmd_vel_unstamped", "/cmd_vel"),
            # optional 
            ("/diffbot_base_controller/cmd_vel_out", "/cmd_vel_out"),
        ],
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[robot_description],
        output="screen",
    )

    jsb_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    diff_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["diffbot_base_controller", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    delay_diff_after_jsb = RegisterEventHandler(
        OnProcessExit(target_action=jsb_spawner, on_exit=[diff_spawner])
    )

    ekf_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[ekf_yaml],
        remappings=[
            ("odometry/filtered", "/odom"),
        ],
    )

    return LaunchDescription([
        declare_device, declare_baud,
        control_node, robot_state_publisher,
        jsb_spawner, delay_diff_after_jsb,
        ekf_node,
    ])
