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
  rangefinder_sampling_ratio = 1,
  odometry_sampling_ratio = 1.,
  fixed_frame_pose_sampling_ratio = 1.,
  imu_sampling_ratio = 1.,
  landmarks_sampling_ratio = 1.,
  publish_frame_projected_to_2d = true,
}

MAP_BUILDER.use_trajectory_builder_2d = true

TRAJECTORY_BUILDER_2D.use_imu_data = true

-- 运动滤波器：降低阈值，更频繁插入节点并用扫描匹配修正，减少 odom 累积误差
TRAJECTORY_BUILDER_2D.motion_filter.max_time_seconds = 0.5
TRAJECTORY_BUILDER_2D.motion_filter.max_distance_meters = 0.1
TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = 0.05

TRAJECTORY_BUILDER_2D.submaps.num_range_data =60
TRAJECTORY_BUILDER_2D.submaps.grid_options_2d.resolution = 0.04

-- 启用在线相关扫描匹配：对低质量雷达更鲁棒，减少跳匹配
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = true
-- 收紧搜索窗口：减少匹配到错误位姿的可能(odom 旋转误差较大, 窗口过大易误匹配)
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.linear_search_window = 0.10
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.angular_search_window = 0.10

-- Ceres 扫描匹配权重：提高平移/旋转权重 = 更信任扫描匹配,
-- 减少对 odom 的强信任，避免被 odom 旋转漂移带歪墙体
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.occupied_space_weight = 12.
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight = 40.
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight = 60.

-- 位姿图优化：更频繁回环修正，降低回环门槛，尽早纠正累积误差 
MAP_BUILDER.pose_graph.optimize_every_n_nodes = 30                                     
MAP_BUILDER.pose_graph.constraint_builder.min_score = 0.50

return options
