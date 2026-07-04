import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    sm_share = get_package_share_directory("single_motor_control")
    nav2_share = get_package_share_directory("nav2_bringup")

    # Frozen Cartographer state to localize against. Produced from a live
    # mapping run via:
    #   ros2 service call /write_state cartographer_ros_msgs/srv/WriteState \
    #     "{filename: '<path>.pbstream', include_unfinished_submaps: true}"
    declare_pbstream = DeclareLaunchArgument(
        "map_pbstream",
        default_value="/home/ros25/ros2/test2_ws/maps/carto_final.pbstream",
        description="Frozen Cartographer state (.pbstream) to localize in",
    )
    map_pbstream = LaunchConfiguration("map_pbstream")

    # Fail FAST and READABLY if the pbstream doesn't exist. Without this,
    # cartographer_node SIGABRTs on the missing file, then Nav2 collapses
    # minutes later with cryptic errors while the rest of the stack zombies
    # on (observed 2026-07-04 21:24 with a literal '/path/to/other.pbstream').
    def check_pbstream(context):
        path = map_pbstream.perform(context)
        if not os.path.isfile(path):
            raise RuntimeError(
                f"map_pbstream '{path}' does not exist — pass a real "
                f".pbstream (e.g. /home/ros25/ros2/test2_ws/maps/"
                f"carto_final.pbstream) or omit the argument for the default.")
        return []

    # ── t=0  Robot hardware + lidar + EKF ────────────────────────────────────
    # Same base as nav_bringup / explore_bringup: odom→base_footprint TF,
    # /scan, /scan_filtered, /wheel/odom, /odom (EKF).
    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("single_motor_control"),
                                  "launch", "robot_with_lidar.launch.py"])
        ),
        launch_arguments={"launch_rviz": "false"}.items(),
    )

    # ── t≈12s  Cartographer pure localization ────────────────────────────────
    # REPLACES map_server + amcl entirely: loads the frozen pose graph and
    # publishes map→odom by scan-matching against it (EKF keeps
    # odom→base_footprint, same TF contract as every other mode).
    # The occupancy grid node renders the frozen submaps to /map so Nav2's
    # global costmap static_layer and RViz work unchanged.
    # NOTE: start the robot at/near the mapping run's start pose — the new
    # trajectory begins at the frozen map's origin.
    carto_localization = Node(
        package="cartographer_ros",
        executable="cartographer_node",
        name="cartographer_node",
        output="screen",
        parameters=[{"use_sim_time": False}],
        arguments=[
            "-configuration_directory", os.path.join(sm_share, "config"),
            "-configuration_basename", "carto_localization.lua",
            "-load_state_filename", map_pbstream,
        ],
    )
    occupancy_grid = Node(
        package="cartographer_ros",
        executable="cartographer_occupancy_grid_node",
        name="cartographer_occupancy_grid_node",
        output="screen",
        parameters=[{"use_sim_time": False}],
        arguments=["-resolution", "0.05", "-publish_period_sec", "1.0"],
    )

    # ── t≈22s  Nav2 navigation ───────────────────────────────────────────────
    # Same nav2_params as exploration: Smac 2D (allow_unknown false),
    # two-source costmaps, ObstacleFootprint critic, no-spin behavior tree.
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_share, "launch", "navigation_launch.py")
        ),
        launch_arguments={
            "params_file": os.path.join(sm_share, "config", "nav2_params.yaml"),
            "use_sim_time": "false",
        }.items(),
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", os.path.join(sm_share, "rviz", "explore.rviz")],
        output="screen",
    )

    # Patrol is NOT auto-started here: patrol_waypoints.yaml coordinates were
    # picked in the OLD room map's frame and do not match carto_final's
    # frame. Verify localization in RViz first, pick new waypoints (Publish
    # Point / Nav2 Goal), update patrol_waypoints.yaml, then run:
    #   python3 /home/ros25/ros2/test2_ws/patrol.py
    return LaunchDescription([
        declare_pbstream,
        OpaqueFunction(function=check_pbstream),
        robot,
        TimerAction(period=12.0, actions=[carto_localization, occupancy_grid]),
        TimerAction(period=22.0, actions=[navigation]),
        rviz,
    ])
