/*
 * 基于 pointcloud_to_laserscan 修改, 增加强度过滤、投影面选择
 * 原始版权: Copyright (c) 2010-2012, Willow Garage, Inc.
 */
#ifndef DY_POINTCLOUD_TO_LASERSCAN__DY_POINTCLOUD_TO_LASERSCAN_NODE_HPP_
#define DY_POINTCLOUD_TO_LASERSCAN__DY_POINTCLOUD_TO_LASERSCAN_NODE_HPP_

#include <atomic>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/message_filter.h>
#include <tf2_ros/transform_listener.h>
#include <message_filters/subscriber.h>

namespace dy_pointcloud_to_laserscan
{

class DyPointCloudToLaserScanNode : public rclcpp::Node
{
public:
  explicit DyPointCloudToLaserScanNode(const rclcpp::NodeOptions & options);
  ~DyPointCloudToLaserScanNode();

private:
  void subscriptionListenerThreadLoop();
  void cloudCallback(sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud_msg);

  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr pub_;
  message_filters::Subscriber<sensor_msgs::msg::PointCloud2> sub_;

  std::unique_ptr<tf2_ros::Buffer> tf2_;
  std::unique_ptr<tf2_ros::TransformListener> tf2_listener_;
  std::unique_ptr<tf2_ros::MessageFilter<sensor_msgs::msg::PointCloud2>> message_filter_;

  std::string target_frame_;
  double tolerance_;
  int input_queue_size_;
  double min_height_, max_height_;
  double angle_min_, angle_max_, angle_increment_;
  double scan_time_, range_min_, range_max_, inf_epsilon_;
  bool use_inf_;

  // 强度过滤
  double int_min_, int_max_;

  // ===== 稳定性优化(抑制抖动/乱跳) =====
  // 每个角度扇区取最近多少比例的点作为代表(0~1), 抑制单点噪点
  double filter_percentile_;
  // EMA 平滑系数(0~1): 越小越平滑, 越大越跟手
  double smooth_alpha_;
  // 帧间跳变抑制阈值(米): 某角度当前值相对上一帧超限则沿用上一帧
  double jump_threshold_;
  // 平滑总开关
  bool smooth_enable_;

  // ===== 窄道清晰度优化 =====
  // 扇区代表点策略: "percentile"(按分位取最近) 或 "median"(取中位数, 更抗噪)
  std::string sector_stat_;
  // 角度邻域微滤波窗口(奇数, 0=关闭): 对相邻角做中值/均值, 消除窄道两侧锯齿
  int neighbor_window_;
  // 邻域统计方式: "median" 或 "mean"
  std::string neighbor_stat_;
  // 提升窄道清晰度的总开关(可单独关闭以完全保留旧行为)
  bool narrow_enhance_enable_;

  // 上一帧的扫描值(用于 EMA 与跳变抑制), 与 ranges_size 等长
  std::vector<float> last_ranges_;
  // 上一帧的 frame_id, 用于判断是否同一坐标系/同一批点云
  std::string last_frame_id_;

  // 投影面: "xy"(雷达/水平安装), "xz"(深度相机/光学坐标系, z=前方)
  std::string ground_plane_;

  // 是否始终订阅点云(不等待 scan 订阅者)
  bool always_subscribe_;

  std::thread subscription_listener_thread_;
  std::atomic<bool> alive_{true};
};

}  // namespace dy_pointcloud_to_laserscan

#endif  // DY_POINTCLOUD_TO_LASERSCAN__DY_POINTCLOUD_TO_LASERSCAN_NODE_HPP_
