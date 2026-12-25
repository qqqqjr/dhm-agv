/*
 * 基于 pointcloud_to_laserscan_node.cpp 修改
 * 新增: 强度过滤、投影面选择(支持深度相机光学坐标系)
 * 原始作者: Paul Bovbel, Copyright (c) 2010-2012, Willow Garage, Inc.
 */
#include "dy_pointcloud_to_laserscan/dy_pointcloud_to_laserscan_node.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <numeric>
#include <string>
#include <utility>
#include <vector>

#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2_sensor_msgs/tf2_sensor_msgs.hpp"
#include "tf2_ros/create_timer_ros.h"

namespace dy_pointcloud_to_laserscan
{

DyPointCloudToLaserScanNode::DyPointCloudToLaserScanNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("dy_pointcloud_to_laserscan", options)
{
  target_frame_     = this->declare_parameter("target_frame", "");
  tolerance_        = this->declare_parameter("transform_tolerance", 0.01);
  input_queue_size_ = this->declare_parameter("queue_size",
      static_cast<int>(std::thread::hardware_concurrency()));
  min_height_       = this->declare_parameter("min_height",
      std::numeric_limits<double>::lowest());
  max_height_       = this->declare_parameter("max_height",
      std::numeric_limits<double>::max());
  angle_min_        = this->declare_parameter("angle_min", -M_PI);
  angle_max_        = this->declare_parameter("angle_max", M_PI);
  angle_increment_  = this->declare_parameter("angle_increment", M_PI / 180.0);
  scan_time_        = this->declare_parameter("scan_time", 1.0 / 30.0);
  range_min_        = this->declare_parameter("range_min", 0.0);
  range_max_        = this->declare_parameter("range_max",
      std::numeric_limits<double>::max());
  inf_epsilon_      = this->declare_parameter("inf_epsilon", 1.0);
  use_inf_          = this->declare_parameter("use_inf", true);

  // ===== 强度过滤 =====
  int_min_ = this->declare_parameter("intensity_min", 0.0);
  int_max_ = this->declare_parameter("intensity_max",
      std::numeric_limits<double>::max());

  // ===== 稳定性优化(抑制抖动/乱跳) =====
  // 说明: 想保留更多点, 把 filter_percentile 调到 >=1.0 (禁用分位过滤, 保留每扇区最近点)
  smooth_enable_      = this->declare_parameter("smooth_enable", true);
  filter_percentile_  = this->declare_parameter("filter_percentile", 1.0);
  smooth_alpha_       = this->declare_parameter("smooth_alpha", 0.4);
  jump_threshold_     = this->declare_parameter("jump_threshold", 0.3);

  // ===== 窄道清晰度优化 =====
  narrow_enhance_enable_ = this->declare_parameter("narrow_enhance_enable", false);
  sector_stat_           = this->declare_parameter("sector_stat", "percentile");
  neighbor_window_       = this->declare_parameter("neighbor_window", 0);
  neighbor_stat_         = this->declare_parameter("neighbor_stat", "median");

  // ===== 投影面选择: "xy"(雷达/水平) 或 "xz"(深度相机, z=前方) =====
  ground_plane_ = this->declare_parameter("ground_plane", "xy");

  // ===== 是否始终订阅(不等待 scan 下游订阅者) =====
  always_subscribe_ = this->declare_parameter("always_subscribe", false);

  pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>(
      "scan", rclcpp::SensorDataQoS());

  using std::placeholders::_1;
  if (!target_frame_.empty()) {
    tf2_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    auto timer_interface = std::make_shared<tf2_ros::CreateTimerROS>(
      this->get_node_base_interface(), this->get_node_timers_interface());
    tf2_->setCreateTimerInterface(timer_interface);
    tf2_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf2_);
    message_filter_ =
      std::make_unique<tf2_ros::MessageFilter<sensor_msgs::msg::PointCloud2>>(
        sub_, *tf2_, target_frame_, input_queue_size_,
        this->get_node_logging_interface(),
        this->get_node_clock_interface());
    message_filter_->registerCallback(
      std::bind(&DyPointCloudToLaserScanNode::cloudCallback, this, _1));
  } else {
    sub_.registerCallback(
      std::bind(&DyPointCloudToLaserScanNode::cloudCallback, this, _1));
  }

  // 如果 always_subscribe, 立即订阅点云
  if (always_subscribe_) {
    // 点云单帧可能高达数 MB(640x480 深度点云约 4.9MB/帧),
    // 使用 RELIABLE 会在订阅端处理不及时时触发 NACK 重传/心跳风暴,
    // 大量挤占 CPU 与内存带宽(实测导致 ydlidar 串口丢字节、Checksum error)。
    // 这里改用 BEST_EFFORT: 旧数据没有价值, 丢帧远优于重传。
    rclcpp::QoS qos{rclcpp::KeepLast(input_queue_size_)};
    qos.best_effort();
    sub_.subscribe(this, "cloud_in", qos.get_rmw_qos_profile());
    RCLCPP_INFO(get_logger(), "始终订阅模式: 直接订阅 cloud_in");
  }

  subscription_listener_thread_ = std::thread(
    std::bind(&DyPointCloudToLaserScanNode::subscriptionListenerThreadLoop,
              this));

  RCLCPP_INFO(get_logger(),
    "dy_pointcloud_to_laserscan: ground_plane=%s, intensity[%.0f,%.0f], always_subscribe=%s, "
    "narrow_enhance=%s sector_stat=%s neighbor_window=%d",
    ground_plane_.c_str(), int_min_, int_max_, always_subscribe_ ? "true" : "false",
    narrow_enhance_enable_ ? "true" : "false", sector_stat_.c_str(), neighbor_window_);
}

DyPointCloudToLaserScanNode::~DyPointCloudToLaserScanNode()
{
  alive_.store(false);
  subscription_listener_thread_.join();
}

void DyPointCloudToLaserScanNode::subscriptionListenerThreadLoop()
{
  // 如果始终订阅模式, 不需要按需订阅/取消订阅
  if (always_subscribe_) return;

  rclcpp::Context::SharedPtr context =
    this->get_node_base_interface()->get_context();
  const std::chrono::milliseconds timeout(100);

  while (rclcpp::ok(context) && alive_.load()) {
    int count = pub_->get_subscription_count() +
                pub_->get_intra_process_subscription_count();
    if (count > 0) {
      if (!sub_.getSubscriber()) {
        RCLCPP_INFO(get_logger(),
          "Got subscriber, subscribing to pointcloud");
        rclcpp::QoS qos{rclcpp::KeepLast(input_queue_size_)};
        qos.best_effort();
        sub_.subscribe(this, "cloud_in", qos.get_rmw_qos_profile());
      }
    } else if (sub_.getSubscriber()) {
      RCLCPP_INFO(get_logger(),
        "No subscribers, unsubscribing from pointcloud");
      sub_.unsubscribe();
    }
    rclcpp::Event::SharedPtr event = this->get_graph_event();
    this->wait_for_graph_change(event, timeout);
  }
  sub_.unsubscribe();
}

void DyPointCloudToLaserScanNode::cloudCallback(
  sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud_msg)
{
  auto scan_msg = std::make_unique<sensor_msgs::msg::LaserScan>();
  scan_msg->header = cloud_msg->header;
  if (!target_frame_.empty())
    scan_msg->header.frame_id = target_frame_;

  scan_msg->angle_min       = angle_min_;
  scan_msg->angle_max       = angle_max_;
  scan_msg->angle_increment = angle_increment_;
  scan_msg->time_increment  = 0.0;
  scan_msg->scan_time       = scan_time_;
  scan_msg->range_min       = range_min_;
  scan_msg->range_max       = range_max_;

  uint32_t ranges_size = std::ceil(
    (scan_msg->angle_max - scan_msg->angle_min) / scan_msg->angle_increment);

  if (use_inf_)
    scan_msg->ranges.assign(ranges_size, std::numeric_limits<float>::infinity());
  else
    scan_msg->ranges.assign(ranges_size, scan_msg->range_max + inf_epsilon_);

  // TF transform
  if (scan_msg->header.frame_id != cloud_msg->header.frame_id) {
    try {
      auto cloud = std::make_shared<sensor_msgs::msg::PointCloud2>();
      tf2_->transform(*cloud_msg, *cloud, target_frame_,
                      tf2::durationFromSec(tolerance_));
      cloud_msg = cloud;
    } catch (tf2::TransformException & ex) {
      RCLCPP_ERROR_STREAM(get_logger(), "Transform failure: " << ex.what());
      return;
    }
  }

  // 检查是否有 intensity 字段
  bool has_intensity = false;
  for (const auto &f : cloud_msg->fields)
    if (f.name == "intensity") { has_intensity = true; break; }

  auto iter_i = has_intensity
    ? std::make_unique<sensor_msgs::PointCloud2ConstIterator<float>>(
        *cloud_msg, "intensity")
    : nullptr;

  // ===== 根据投影面确定: 平面两轴(a1,a2) 和 高度轴(ha) =====
  // xy: 平面=x/y, 高度=z  (雷达/水平安装的激光传感器, x前/y左/z上)
  // xz: 平面=x/z, 高度=y  (旧的深度相机投影, 但会把"左"当"后", 不推荐)
  // depth: 深度相机光学坐标系 (x右/y下/z前), 水平角=atan2(x,z), 前向为z
  bool use_xz = (ground_plane_ == "xz");
  bool use_depth = (ground_plane_ == "depth");

  // ===== 各层过滤计数 =====
  int total_count = 0;
  int cnt_nan     = 0;
  int cnt_height  = 0;
  int cnt_int     = 0;
  int cnt_range   = 0;
  int cnt_angle   = 0;

  // 分位统计: 每个角度扇区收集该扇区内所有有效距离
  // smooth_enable 且 filter_percentile_<1 时启用"扇区分位"代替"最近点"
  bool use_percentile = smooth_enable_ &&
                        filter_percentile_ > 0.0 && filter_percentile_ < 1.0;
  std::vector<std::vector<float>> sector_ranges;
  if (use_percentile) {
    sector_ranges.resize(ranges_size);
  }

  // iterate points
  for (sensor_msgs::PointCloud2ConstIterator<float>
        iter_x(*cloud_msg, "x"),
        iter_y(*cloud_msg, "y"),
        iter_z(*cloud_msg, "z");
       iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z)
  {
    total_count++;
    if (has_intensity) ++(*iter_i);

    if (std::isnan(*iter_x) || std::isnan(*iter_y) || std::isnan(*iter_z)) {
      cnt_nan++;
      continue;
    }

    // 高度过滤: xz 模式过滤 y, xy 模式过滤 z, depth 模式高度=y
    double height_val = use_xz || use_depth ? *iter_y : *iter_z;
    if (height_val > max_height_ || height_val < min_height_) {
      cnt_height++;
      continue;
    }

    // 强度过滤
    if (has_intensity) {
      float intens = **iter_i;
      if (intens < int_min_ || intens > int_max_) {
        cnt_int++;
        continue;
      }
    }

    // ===== 投影 =====
    // xy : 平面=x/y, 前向=x, 左右=y    (雷达)
    // xz : 平面=x/z, 前向=x, 左右=z    (旧深度, 会把左当后, 不推荐)
    // depth: 水平角=atan2(x,z), 前向=z, 左右=x (深度相机光学坐标系, 左右对称)
    double range = 0.0;
    double angle = 0.0;
    if (use_depth) {
      // 深度相机光学坐标系: x右/y下/z前。
      // 转成雷达约定角度: 前向(深度z) -> 雷达x; 左(深度-x) -> 雷达y。
      // 于是 angle=atan2(-x, z), 前向0°, 左(+x一侧的反方向)为正。
      range = std::hypot(*iter_z, *iter_x);
      angle = std::atan2(-(*iter_x), *iter_z);
    } else {
      double axis_a = *iter_x;                         // 第一轴始终是 x
      double axis_b = use_xz ? *iter_z : *iter_y;      // 第二轴: z 或 y
      range = std::hypot(axis_a, axis_b);
      angle = std::atan2(axis_b, axis_a);
    }
    if (range < range_min_) {
      cnt_range++;
      continue;
    }
    if (range > range_max_) {
      cnt_range++;
      continue;
    }
    if (angle < scan_msg->angle_min || angle > scan_msg->angle_max) {
      cnt_angle++;
      continue;
    }

    int index = static_cast<int>((angle - scan_msg->angle_min) /
                                  scan_msg->angle_increment);
    // 角度越界防御(浮点误差)
    if (index < 0 || index >= static_cast<int>(ranges_size)) {
      cnt_angle++;
      continue;
    }

    if (use_percentile) {
      // 收集到扇区, 稍后统一做分位
      sector_ranges[index].push_back(static_cast<float>(range));
    } else {
      // 兼容旧行为: 每个角度取最近点
      if (range < scan_msg->ranges[index]) {
        scan_msg->ranges[index] = static_cast<float>(range);
      }
    }
  }

  // ===== 稳定性优化: 扇区分位 + 帧间平滑 + 跳变抑制 =====
  if (smooth_enable_) {
    bool same_frame = (last_frame_id_ == cloud_msg->header.frame_id) &&
                      !last_ranges_.empty() &&
                      (last_ranges_.size() == ranges_size);

    // 是否启用窄道清晰度增强(扇区中值 + 角度邻域滤波)
    bool use_median = narrow_enhance_enable_ && (sector_stat_ == "median");
    int win = narrow_enhance_enable_ ? neighbor_window_ : 0;

    std::vector<float> cur_ranges(ranges_size,
                                  std::numeric_limits<float>::infinity());

    for (size_t i = 0; i < ranges_size; ++i) {
      float raw = std::numeric_limits<float>::infinity();

      if (use_percentile) {
        auto & sec = sector_ranges[i];
        if (!sec.empty()) {
          std::sort(sec.begin(), sec.end());
          if (use_median) {
            // 取中位数: 不受前方单点近障碍干扰, 得到稳定的墙距离
            size_t mid = sec.size() / 2;
            raw = sec[mid];
          } else {
            size_t count = static_cast<size_t>(
              std::max(1.0, std::floor(sec.size() * filter_percentile_)));
            raw = sec[count - 1];
          }
        }
      } else {
        raw = scan_msg->ranges[i];
      }

      cur_ranges[i] = raw;
    }

    // 角度邻域微滤波: 消除窄道两侧的锯齿/离群角
    if (win > 1) {
      int half = win / 2;
      std::vector<float> nbr;
      nbr.reserve(win);
      std::vector<float> filtered = cur_ranges;
      for (size_t i = 0; i < ranges_size; ++i) {
        float center = cur_ranges[i];
        if (!std::isfinite(center)) { filtered[i] = center; continue; }
        nbr.clear();
        nbr.push_back(center);
        for (int k = 1; k <= half; ++k) {
          long li = static_cast<long>(i) - k;
          long ri = static_cast<long>(i) + k;
          if (li >= 0) {
            float v = cur_ranges[static_cast<size_t>(li)];
            if (std::isfinite(v)) nbr.push_back(v);
          }
          if (ri < static_cast<long>(ranges_size)) {
            float v = cur_ranges[static_cast<size_t>(ri)];
            if (std::isfinite(v)) nbr.push_back(v);
          }
        }
        if (nbr.empty()) { filtered[i] = center; continue; }
        if (neighbor_stat_ == "mean") {
          float sum = 0.0f;
          for (float v : nbr) sum += v;
          filtered[i] = sum / static_cast<float>(nbr.size());
        } else {
          std::sort(nbr.begin(), nbr.end());
          filtered[i] = nbr[nbr.size() / 2];
        }
      }
      cur_ranges.swap(filtered);
    }

    for (size_t i = 0; i < ranges_size; ++i) {
      float raw = cur_ranges[i];
      float out = raw;
      if (same_frame) {
        float prev = last_ranges_[i];
        bool prev_valid = std::isfinite(prev);
        bool raw_valid = std::isfinite(raw);

        if (raw_valid && prev_valid) {
          // 跳变抑制: 当前值相对上一帧偏差超过阈值, 沿用上一帧
          if (std::abs(raw - prev) > jump_threshold_) {
            out = prev;
          } else {
            // EMA 平滑
            out = static_cast<float>(smooth_alpha_ * raw +
                                     (1.0 - smooth_alpha_) * prev);
          }
        } else if (!raw_valid) {
          // 当前无值, 沿用上一帧有效值(若上一帧有效)
          out = prev_valid ? prev : raw;
        }
        // 两者都无效则 out=raw(inf)
      }

      scan_msg->ranges[i] = out;
    }
  }

  // 保存本帧数据供下一帧使用
  last_ranges_ = scan_msg->ranges;
  last_frame_id_ = cloud_msg->header.frame_id;

  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 3000,
    "点云统计: 总点数=%d 过滤掉{NAN=%d 高度=%d 强度=%d 距离=%d 角度=%d}",
    total_count, cnt_nan, cnt_height, cnt_int, cnt_range, cnt_angle);

  pub_->publish(std::move(scan_msg));
}

}  // namespace dy_pointcloud_to_laserscan

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(dy_pointcloud_to_laserscan::DyPointCloudToLaserScanNode)
