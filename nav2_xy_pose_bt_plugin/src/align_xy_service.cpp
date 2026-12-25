#include "nav2_xy_pose_bt_plugin/align_xy_service.hpp"

#include "rclcpp/rclcpp.hpp"
#include "behaviortree_cpp_v3/bt_factory.h"

namespace nav2_xy_pose_bt_plugin
{

AlignXYService::AlignXYService(
  const std::string & xml_tag_name,
  const BT::NodeConfiguration & conf,
  const std::string & service_name)
: nav2_behavior_tree::BtServiceNode<xy_pose_server::srv::AlignPose>(
    xml_tag_name, conf, service_name)
{
  getInput("max_retries", max_retries_);
  retries_ = 0;
  // 到点可能需要较长时间(取决于距离), 设置较长超时 (60秒)
  // BtServiceNode 默认超时太短会导致 "Node timed out while executing service call"
  server_timeout_ = std::chrono::milliseconds(60000);
  max_timeout_ = std::chrono::milliseconds(60000);
}

void AlignXYService::on_tick()
{
  // 从黑板读取 goal (PoseStamped, map 系)
  geometry_msgs::msg::PoseStamped goal;
  if (!getInput("goal", goal)) {
    RCLCPP_ERROR(
      node_->get_logger(),
      "[AlignXYService] 未获取到 goal 输入端口");
    return;
  }

  // 提取目标 x,y 填充服务请求
  request_->target_x = goal.pose.position.x;
  request_->target_y = goal.pose.position.y;

  RCLCPP_INFO(
    node_->get_logger(),
    "[AlignXYService] 调用 /align_xy, 目标 (x=%.3f, y=%.3f), 尝试 %d/%d",
    request_->target_x, request_->target_y, retries_ + 1, max_retries_ + 1);
}

BT::NodeStatus AlignXYService::on_completion(
  std::shared_ptr<xy_pose_server::srv::AlignPose::Response> response)
{
  if (response->success) {
    RCLCPP_INFO(
      node_->get_logger(),
      "[AlignXYService] 到点成功: %s", response->message.c_str());
    retries_ = 0;
    return BT::NodeStatus::SUCCESS;
  }

  // 失败: 判断是否还能重试
  RCLCPP_WARN(
    node_->get_logger(),
    "[AlignXYService] 到点失败: %s (尝试 %d/%d)",
    response->message.c_str(), retries_ + 1, max_retries_ + 1);

  retries_++;
  if (retries_ > max_retries_) {
    RCLCPP_ERROR(
      node_->get_logger(),
      "[AlignXYService] 达到最大重试次数 %d, 返回 FAILURE", max_retries_);
    retries_ = 0;
    return BT::NodeStatus::FAILURE;
  }

  // 还有重试机会: 返回 RUNNING, BtServiceNode 下次 tick 会重新发请求
  return BT::NodeStatus::RUNNING;
}

}  // namespace nav2_xy_pose_bt_plugin

// 导出插件
BT_REGISTER_NODES(factory)
{
  BT::NodeBuilder builder =
    [](const std::string & name, const BT::NodeConfiguration & config)
    {
      return std::make_unique<nav2_xy_pose_bt_plugin::AlignXYService>(
        name, config, "align_xy");
    };

  factory.registerBuilder<nav2_xy_pose_bt_plugin::AlignXYService>(
    "AlignXYService", builder);
}
