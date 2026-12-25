#include "nav2_align_yaw_bt_plugin/align_yaw_service.hpp"

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "rclcpp/rclcpp.hpp"
#include "behaviortree_cpp_v3/bt_factory.h"

namespace nav2_align_yaw_bt_plugin
{

AlignYawService::AlignYawService(
  const std::string & xml_tag_name,
  const BT::NodeConfiguration & conf,
  const std::string & service_name)
: nav2_behavior_tree::BtServiceNode<yaw_align_server::srv::AlignYaw>(
    xml_tag_name, conf, service_name)
{
  getInput("max_retries", max_retries_);
  retries_ = 0;
  // 对齐旋转需要几秒到十几秒, 设置较长超时 (30秒)
  // BtServiceNode 默认超时太短会导致 "Node timed out while executing service call"
  server_timeout_ = std::chrono::milliseconds(30000);
  max_timeout_ = std::chrono::milliseconds(30000);
}

void AlignYawService::on_tick()
{
  // 从黑板读取 goal (PoseStamped)
  geometry_msgs::msg::PoseStamped goal;
  if (!getInput("goal", goal)) {
    RCLCPP_ERROR(
      node_->get_logger(),
      "[AlignYawService] 未获取到 goal 输入端口");
    return;
  }

  // 从四元数提取 yaw
  tf2::Quaternion q(
    goal.pose.orientation.x,
    goal.pose.orientation.y,
    goal.pose.orientation.z,
    goal.pose.orientation.w);
  tf2::Matrix3x3 m(q);
  double roll, pitch, yaw;
  m.getRPY(roll, pitch, yaw);

  // 填充服务请求
  request_->target_yaw = yaw;

  RCLCPP_INFO(
    node_->get_logger(),
    "[AlignYawService] 调用 /align_yaw, 目标 yaw=%.3f rad (%.1f°), 尝试 %d/%d",
    yaw, yaw * 180.0 / M_PI, retries_ + 1, max_retries_ + 1);
}

BT::NodeStatus AlignYawService::on_completion(
  std::shared_ptr<yaw_align_server::srv::AlignYaw::Response> response)
{
  if (response->success) {
    RCLCPP_INFO(
      node_->get_logger(),
      "[AlignYawService] 对齐成功: %s", response->message.c_str());
    retries_ = 0;
    return BT::NodeStatus::SUCCESS;
  }

  // 失败: 判断是否还能重试
  RCLCPP_WARN(
    node_->get_logger(),
    "[AlignYawService] 对齐失败: %s (尝试 %d/%d)",
    response->message.c_str(), retries_ + 1, max_retries_ + 1);

  retries_++;
  if (retries_ > max_retries_) {
    RCLCPP_ERROR(
      node_->get_logger(),
      "[AlignYawService] 达到最大重试次数 %d, 返回 FAILURE", max_retries_);
    retries_ = 0;
    return BT::NodeStatus::FAILURE;
  }

  // 还有重试机会: 返回 RUNNING, BtServiceNode 下次 tick 会重新发请求
  return BT::NodeStatus::RUNNING;
}

}  // namespace nav2_align_yaw_bt_plugin

// 导出插件
BT_REGISTER_NODES(factory)
{
  BT::NodeBuilder builder =
    [](const std::string & name, const BT::NodeConfiguration & config)
    {
      return std::make_unique<nav2_align_yaw_bt_plugin::AlignYawService>(
        name, config, "align_yaw");
    };

  factory.registerBuilder<nav2_align_yaw_bt_plugin::AlignYawService>(
    "AlignYawService", builder);
}
