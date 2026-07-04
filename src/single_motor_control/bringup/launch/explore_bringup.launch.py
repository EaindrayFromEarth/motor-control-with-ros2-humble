import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            TimerAction, Shutdown)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (LaunchConfiguration, PathJoinSubstitution,
                                  PythonExpression)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    sm_share = get_package_share_directory("single_motor_control")
    nav2_share = get_package_share_directory("nav2_bringup")

    # ── t=0  Robot hardware + lidar + EKF ────────────────────────────────────
    # Provides: odom→base_footprint TF, /scan, /wheel/odom, /odom (EKF-fused)
    # Same group as nav_bringup — no changes.
    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("single_motor_control"),
                                  "launch", "robot_with_lidar.launch.py"])
        ),
        launch_arguments={"launch_rviz": "false"}.items(),
    )

    # ── SLAM backend selector ────────────────────────────────────────────────
    # slam:=toolbox (default) — slam_toolbox online-async, the proven config
    #                           that built room3/explored_room.
    # slam:=carto             — Cartographer 2D, added as a client option.
    # Both satisfy the same contract for the rest of the stack: map→odom TF
    # (EKF keeps odom→base_footprint) and a raw /map whose unknown cells are
    # -1 (the PATH A requirement below). Cartographer's /map carries
    # probabilistic (non-trinary) values; the frontier_search.cpp
    # threshold-traversal LOCAL PATCH handles that — see
    # patches/m-explore-ros2-local.patch.
    declare_slam = DeclareLaunchArgument(
        "slam",
        default_value="toolbox",
        choices=["toolbox", "carto"],
        description="SLAM backend: slam_toolbox (default) or Cartographer",
    )
    slam_backend = LaunchConfiguration("slam")

    # ── t≈12s  slam_toolbox online-async (replaces map_server + amcl) ────────
    # Provides: map→odom TF, /map, /map_updates.
    # Uses the same slam_params.yaml that built room3, so mapping config is
    # identical. The lifecycle_manager_localization from nav_bringup is NOT
    # included here — slam_toolbox manages its own lifecycle.
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("single_motor_control"),
                                  "launch", "slam.launch.py"])
        ),
        condition=IfCondition(
            PythonExpression(["'", slam_backend, "' == 'toolbox'"])),
    )

    # ── t≈12s (alt)  Cartographer 2D (slam:=carto) ───────────────────────────
    # Provides: map→odom TF, /map at 1 Hz. No /map_updates exists —
    # explore_lite's updates subscription stays silent and the full 1 Hz /map
    # drives frontier refresh, which is faster than slam_toolbox's 2 s
    # map_update_interval anyway.
    slam_carto = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("single_motor_control"),
                                  "launch", "slam_carto.launch.py"])
        ),
        condition=IfCondition(
            PythonExpression(["'", slam_backend, "' == 'carto'"])),
    )

    # ── t≈22s  Nav2 navigation stack ─────────────────────────────────────────
    # controller_server + planner_server + bt_navigator + behavior_server +
    # smoother_server + velocity_smoother + waypoint_follower +
    # lifecycle_manager_navigation.  Costmaps subscribe to /map via
    # static_layer (transient-local QoS — slam_toolbox is compatible).
    # obstacle_layer ON: frontier detection needs real-time scan obstacles.
    # allow_unknown is FALSE (2026-07-04): in a cluttered room, "unknown"
    # is usually furniture the lidar can't see at its scan plane, so paths
    # through unknown are collision risks. Exploration still works because
    # explore_lite (LOCAL PATCH rev 5) clamps every goal back to the last
    # KNOWN-free cell along the ray — the robot nibbles at the frontier
    # edge through observed space only.
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_share, "launch", "navigation_launch.py")
        ),
        launch_arguments={
            "params_file": os.path.join(sm_share, "config", "nav2_params.yaml"),
            "use_sim_time": "false",
        }.items(),
    )

    # ── t≈30s  explore_lite ───────────────────────────────────────────────────
    # costmap subscription — CONFIRMED WORKING CONFIG: PATH A (raw /map).
    #
    # PATH A — raw /map + /map_updates (slam_toolbox direct)  ← ACTIVE
    #   CONFIRMED: unknown cells are -1 in raw /map from the first scan.
    #   Frontier detection works immediately on launch.
    #   Thrashing fix: blacklist radius widened from 5→20 cells (0.25→1.0 m)
    #   in explore.cpp:goalOnBlacklist (LOCAL PATCH — re-apply if repo is
    #   re-cloned).  The upper walled-off cluster near (-1.0, 2.7) now
    #   collapses into one blacklist entry after the first failure instead of
    #   burning 30 s per slightly-shifted centroid.
    #
    # PATH B — /global_costmap/costmap + /global_costmap/costmap_updates
    #   CONFIRMED DEAD: the Nav2 global costmap does NOT publish -1 for
    #   unobserved cells during incremental SLAM mapping.  Frontier detection
    #   sees no free/unknown boundary and immediately stops ("No frontiers
    #   found, stopping.").  Tested live 2026-07-01; do not retry without a
    #   Nav2 config change that forces unknown-cell exposure in the costmap.
    #
    # Sends NavigateToPose goals to bt_navigator's /navigate_to_pose action.
    # Started LAST: Nav2 lifecycle must be fully active before explore issues
    # its first goal.  The 8-second gap after Nav2 (t=22→30) covers
    # bt_navigator activation (~5-6 s in lifecycle).
    #
    # Param notes (room3 = 3.85 × 5.85 m, 0.05 m/cell):
    #   min_frontier_size  0.30 m  — ignore slivers < 6 cells; room is small
    #                                so the default 0.75 m would miss most
    #                                frontiers.  Units: metres (f.size * res).
    #   progress_timeout  15.0 s  — abandon an unreachable frontier and pick
    #                                the next candidate.
    #   potential_scale    5.0    — weights 1/distance-to-frontier; higher
    #                                than default 3.0 biases toward nearest
    #                                frontier → systematic sweep rather than
    #                                ping-ponging across the room.
    #   gain_scale         1.0    — frontier-size weight; kept at default
    #                                since all frontiers are similarly sized
    #                                in a small room.
    #   planner_frequency  0.33 Hz — recompute frontier list every ~3 s;
    #                                default 0.15 Hz (6.7 s) is too sluggish
    #                                for a robot that clears a frontier in 5 s.
    #   min_goal_distance  0.25 m  — LOCAL-PATCH param. Covers ONLY the lidar
    #                                blind ring under the robot (S2 min range
    #                                0.12 m; crescent centroids reach ~0.2 m).
    #                                Do NOT raise it above this to dodge the
    #                                instant-success resend burst — that hid a
    #                                real unexplored wedge at 0.25-0.31 m and
    #                                sealed the map early (carto run
    #                                2026-07-04 13:05). The burst is now
    #                                prevented structurally by the approach-
    #                                overshoot LOCAL PATCH in explore.cpp:
    #                                goals closer than 0.50 m are projected
    #                                0.50 m out along the robot→frontier ray,
    #                                so Nav2 always has to actually move the
    #                                robot and can never instant-succeed.
    explore = Node(
        package="explore_lite",
        executable="explore",
        name="explore_node",
        output="screen",
        parameters=[{
            "use_sim_time": False,
            "robot_base_frame": "base_footprint",
            "costmap_topic": "map",
            "costmap_updates_topic": "map_updates",
            "visualize": True,
            "planner_frequency": 0.33,
            "progress_timeout": 15.0,
            "potential_scale": 5.0,
            "orientation_scale": 0.0,
            "gain_scale": 1.0,
            "transform_tolerance": 0.3,
            "min_frontier_size": 0.30,
            "min_goal_distance": 0.25,
            "return_to_init": True,
        }],
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", os.path.join(sm_share, "rviz", "explore.rviz")],
        output="screen",
    )

    # ── runtime cap ─────────────────────────────────────────────────────────
    # Hard wall-clock limit for unattended runs.  After EXPLORE_CAP_S seconds
    # the launch system shuts down cleanly (SIGINT to all nodes).
    # diff_drive_controller's cmd_vel_timeout (0.50 s) then zeros the wheel
    # commands within half a second, so the robot brakes on its own.
    # Adjust the constant to match the room — room3/explored_room took ~6 min
    # on the last clean run; 720 s = 12 min gives headroom without letting a
    # stuck run grind overnight.
    EXPLORE_CAP_S = 720.0
    runtime_cap = TimerAction(
        period=EXPLORE_CAP_S,
        actions=[Shutdown(reason=f"exploration runtime cap ({int(EXPLORE_CAP_S)} s)")],
    )

    return LaunchDescription([
        declare_slam,
        robot,
        TimerAction(period=12.0, actions=[slam, slam_carto]),
        TimerAction(period=22.0, actions=[navigation]),
        TimerAction(period=30.0, actions=[explore]),
        rviz,
        runtime_cap,
    ])
