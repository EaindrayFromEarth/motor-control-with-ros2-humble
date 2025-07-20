# launch/motor_control.launch.py

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, Command, FindExecutable, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    # Declare args
    device_arg   = DeclareLaunchArgument('device',
                     default_value='/dev/serial/by-id/usb-STMicroelectronics_STM32_Virtual_ComPort_3866345A3433-if00',
                     description='Serial device for STM32-CDC')
    baud_arg     = DeclareLaunchArgument('baud_rate',
                     default_value='57600',
                     description='Baud rate for serial')

    # robot_description (you may not need URDF for a single‑motor test — you could stub it out)
    robot_description = Command([
        PathJoinSubstitution([FindExecutable(name='xacro')]), ' ',
        PathJoinSubstitution([FindPackageShare('single_motor_control'), 'urdf', 'motor.urdf.xacro']),
    ])

    params = [
      {'robot_description': robot_description},
      # controller config
      PathJoinSubstitution([FindPackageShare('single_motor_control'), 'config', 'motor_controllers.yaml']),
      # hardware plugin parameters
      {'device': LaunchConfiguration('device')},
      {'baud_rate': LaunchConfiguration('baud_rate')},
    ]

    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=params,
        output='screen'
    )

    spawner_js = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster',
                   '--controller-manager', '/controller_manager'],
    );
    spawner_vel = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['motor_velocity_controller',
                   '--controller-manager', '/controller_manager'],
    );

    return LaunchDescription([
      device_arg, baud_arg,
      control_node, spawner_js, spawner_vel
    ])
