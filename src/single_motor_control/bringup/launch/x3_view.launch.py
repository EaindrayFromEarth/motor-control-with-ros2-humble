from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, LifecycleNode
import os


def generate_launch_description():
    # share directories
    yd_share = get_package_share_directory('ydlidar_ros2_driver')
    sm_share = get_package_share_directory('single_motor_control')

    # IMPORTANT: installed path is ".../share/single_motor_control/rviz/..."
    rviz_config_file = os.path.join(sm_share, 'rviz', 'ydlidar_fixed_qos.rviz')

    params_file = LaunchConfiguration('params_file')

    params_declare = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(yd_share, 'params', 'X3.yaml'),
        description='Path to YDLidar X3 params file'
    )

    # YDLidar node (Lifecycle)
    driver_node = LifecycleNode(
        package='ydlidar_ros2_driver',
        executable='ydlidar_ros2_driver_node',
        name='ydlidar_ros2_driver_node',
        output='screen',
        emulate_tty=True,
        parameters=[params_file],
        namespace='/',
    )

    # RViz (loads your saved config with BestEffort QoS)
    rviz2_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_file],
        output='screen',
    )

    return LaunchDescription([
        params_declare,
        driver_node,
        rviz2_node,
    ])
