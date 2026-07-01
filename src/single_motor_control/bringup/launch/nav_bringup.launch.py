import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, TimerAction, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    sm_share = get_package_share_directory("single_motor_control")
    nav2_share = get_package_share_directory("nav2_bringup")

    map_yaml = LaunchConfiguration("map")
    params_file = LaunchConfiguration("params_file")

    declare_map = DeclareLaunchArgument(
        "map",
        default_value="/home/ros25/ros2/test2_ws/maps/explored_room.yaml",
    )
    declare_params = DeclareLaunchArgument(
        "params_file",
        default_value=os.path.join(sm_share, "config", "nav2_params.yaml"),
    )

    # 1) Robot hardware + lidar + EKF + RViz
    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("single_motor_control"),
                                  "launch", "robot_with_lidar.launch.py"])
        ),
        launch_arguments={"launch_rviz": "false"}.items(),
    )

    # 2) Localization (map_server + amcl)
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_share, "launch", "localization_launch.py")
        ),
        launch_arguments={
            "map": map_yaml,
            "params_file": params_file,
            "use_sim_time": "false",
        }.items(),
    )

    # 3) Navigation (planner + controller + bt + behaviors)
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_share, "launch", "navigation_launch.py")
        ),
        launch_arguments={
            "params_file": params_file,
            "use_sim_time": "false",
        }.items(),
    )

    # Stagger startup: serial + TF tree + EKF must be up before localization
    # and nav start, or you race the map→odom consumer chain.
    return LaunchDescription([
        declare_map,
        declare_params,
        robot,
        TimerAction(period=12.0, actions=[localization]),
        TimerAction(period=18.0, actions=[navigation]),
        TimerAction(period=22.0, actions=[
            ExecuteProcess(
                cmd=['python3', '/home/ros25/ros2/test2_ws/patrol.py',
                     '--waypoints', '/home/ros25/ros2/test2_ws/waypoints.yaml'],
                output='screen',
            )
        ]),
    ])
