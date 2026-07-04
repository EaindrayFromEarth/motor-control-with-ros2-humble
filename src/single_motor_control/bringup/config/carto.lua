-- Cartographer 2D config for the diffbot (YDLidar S2 + STM32 diff drive).
-- Selected via slam:=carto in explore_bringup.launch.py.
--
-- TF contract — identical to slam_toolbox so Nav2/explore need no changes:
--   Cartographer publishes map→odom ONLY.
--   robot_localization EKF keeps owning odom→base_footprint
--   (provide_odom_frame = false, published_frame = "odom").
--
-- The IMU is NOT consumed directly (use_imu_data = false): its yaw rate
-- already flows into /odom through the EKF, and consuming it here would
-- force tracking_frame to be the IMU link. /odom (50 Hz) is used as the
-- odometry prior instead (use_odometry = true).

include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  map_frame = "map",
  tracking_frame = "base_footprint",
  published_frame = "odom",
  odom_frame = "odom",
  provide_odom_frame = false,
  publish_frame_projected_to_2d = true,
  use_odometry = true,
  use_nav_sat = false,
  use_landmarks = false,
  num_laser_scans = 1,
  num_multi_echo_laser_scans = 0,
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds = 0,
  lookup_transform_timeout_sec = 0.3,
  submap_publish_period_sec = 0.3,
  pose_publish_period_sec = 5e-3,
  trajectory_publish_period_sec = 30e-3,
  rangefinder_sampling_ratio = 1.,
  odometry_sampling_ratio = 1.,
  fixed_frame_pose_sampling_ratio = 1.,
  imu_sampling_ratio = 1.,
  landmarks_sampling_ratio = 1.,
}

MAP_BUILDER.use_trajectory_builder_2d = true

TRAJECTORY_BUILDER_2D.use_imu_data = false
-- Range limits match slam_params.yaml (S2 lidar, small room).
TRAJECTORY_BUILDER_2D.min_range = 0.12
TRAJECTORY_BUILDER_2D.max_range = 6.0
-- Rays past max_range clear free space for this length; matches the 3.0 m
-- raytrace_max_range used by both Nav2 costmaps.
TRAJECTORY_BUILDER_2D.missing_data_ray_length = 3.0
-- No direct IMU → real-time correlative matcher needed for rotation robustness.
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = true
-- Motion filter thresholds scaled down for a slow robot (≤0.26 m/s), same
-- philosophy as minimum_travel_distance/heading 0.05 in slam_params.yaml.
TRAJECTORY_BUILDER_2D.motion_filter.max_time_seconds = 2.0
TRAJECTORY_BUILDER_2D.motion_filter.max_distance_meters = 0.05
TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = math.rad(3.)
-- Small submaps so loop closure engages within a 4×6 m room.
TRAJECTORY_BUILDER_2D.submaps.num_range_data = 35
TRAJECTORY_BUILDER_2D.submaps.grid_options_2d.resolution = 0.05
-- Crisper walls / faster speckle decay than the 0.55/0.49 defaults.
-- Diffuse mid-probability cells at wall edges and stray glancing returns
-- were being marked into the Nav2 costmap and, padded by robot_radius,
-- sealed the ~0.6 m corridor mouth (run 2026-07-04 13:19). Stronger hits
-- sharpen confirmed walls; stronger misses clear noise in fewer passes.
TRAJECTORY_BUILDER_2D.submaps.range_data_inserter.probability_grid_range_data_inserter.hit_probability = 0.60
TRAJECTORY_BUILDER_2D.submaps.range_data_inserter.probability_grid_range_data_inserter.miss_probability = 0.45

-- Optimize frequently: nodes accumulate slowly on a slow robot.
POSE_GRAPH.optimize_every_n_nodes = 20
POSE_GRAPH.constraint_builder.min_score = 0.65
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.7

return options
