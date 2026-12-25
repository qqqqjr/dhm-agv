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

-- 运动滤波器：降低阈值，更频繁插入节点并用扫描匹配修正，减少 odom 累积误差
TRAJECTORY_BUILDER_2D.motion_filter.max_time_seconds = 0.5
TRAJECTORY_BUILDER_2D.motion_filter.max_distance_meters = 0.1
TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = 0.1

-- 子图配置：增大每个子图的扫描数，子图更稳定
TRAJECTORY_BUILDER_2D.submaps.num_range_data = 80
TRAJECTORY_BUILDER_2D.submaps.grid_options_2d.resolution = 0.05

-- 启用在线相关扫描匹配：对低质量雷达更鲁棒，减少跳匹配
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = true
-- 增大搜索窗口：扫描匹配在更大范围内找最优匹配，更准(雷达匹配比odom准)
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.linear_search_window = 0.2
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.angular_search_window = 0.4

-- Ceres 扫描匹配权重：降低平移/旋转权重 = 让扫描匹配更有发言权，
-- 减少对 odom 的强信任，避免被 odom 带偏产生拉扯感(odom 旋转误差较大)
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.occupied_space_weight = 5.
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight = 3.
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight = 5.

-- 位姿图优化：保持适中优化频率，减少地图跳变
MAP_BUILDER.pose_graph.optimize_every_n_nodes = 120
MAP_BUILDER.pose_graph.constraint_builder.min_score = 0.6

return options
