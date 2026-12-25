include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  map_frame = "map",
  tracking_frame = "base_link",
  published_frame = "odom",
  odom_frame = "odom",
  provide_odom_frame = false,
  use_odometry = true,
  use_nav_sat = false,
  use_landmarks = false,
  num_laser_scans = 1,
  num_multi_echo_laser_scans = 0,
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds = 0,
  lookup_transform_timeout_sec = 0.2,
  submap_publish_period_sec = 0.3,
  pose_publish_period_sec = 5e-3,
  trajectory_publish_period_sec = 30e-3,
  rangefinder_sampling_ratio = 1.,
  odometry_sampling_ratio = 1.,
  fixed_frame_pose_sampling_ratio = 1.,
  imu_sampling_ratio = 0.,
  landmarks_sampling_ratio = 1.,
  publish_frame_projected_to_2d = true,
}

MAP_BUILDER.use_trajectory_builder_2d = true

TRAJECTORY_BUILDER_2D.use_imu_data = false

-- 建图分辨率(米/栅格): 越小越精细、内存与计算越大
-- 注意: 必须与 launch 里 occupancy_grid 的 -resolution 保持一致, 否则出图会被下采样
TRAJECTORY_BUILDER_2D.submaps.grid_options_2d.resolution = 0.02

-- submap控制: 大submap适合长走廊, 抗局部漂移
TRAJECTORY_BUILDER_2D.submaps.num_range_data = 160  -- 默认90, 长走廊调到150-200更稳

-- scan-match 阈值: 降低 translation/rotation 容忍, 更严的子图拼接
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight = 40.0
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight = 40.0

-- 回环检测
POSE_GRAPH.optimize_every_n_nodes = 90               -- 每N个节点优化一次

return options