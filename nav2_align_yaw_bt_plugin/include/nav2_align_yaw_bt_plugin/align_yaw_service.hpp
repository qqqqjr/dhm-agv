#ifndef NAV2_ALIGN_YAW_BT_PLUGIN__ALIGN_YAW_SERVICE_HPP_
#define NAV2_ALIGN_YAW_BT_PLUGIN__ALIGN_YAW_SERVICE_HPP_

#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_behavior_tree/bt_service_node.hpp"
#include "yaw_align_server/srv/align_yaw.hpp"

namespace nav2_align_yaw_bt_plugin
{

/**
 * @brief BT 节点: 调用 /align_yaw 服务对齐目标朝向
 *
 * 输入端口:
 *   - service_name (string, 默认 "align_yaw"): 服务名
 *   - goal        (PoseStamped): 导航目标, 从中提取目标 yaw
 *   - max_retries (int, 默认 3): 失败重试次数
 *
 * Humble BtServiceNode API:
 *   - 构造函数签名: (name, conf, service_name)
 *   - 重写 on_tick() 填充 request_
 *   - 重写 on_completion(response) 返回 NodeStatus
 */
class AlignYawService : public nav2_behavior_tree::BtServiceNode<yaw_align_server::srv::AlignYaw>
{
public:
  AlignYawService(
    const std::string & xml_tag_name,
    const BT::NodeConfiguration & conf,
    const std::string & service_name);

  static BT::PortsList providedPorts()
  {
    return providedBasicPorts(
      {
        BT::InputPort<geometry_msgs::msg::PoseStamped>("goal", "导航目标 PoseStamped"),
        BT::InputPort<int>("max_retries", 3, "失败重试次数"),
      });
  }

  void on_tick() override;
  BT::NodeStatus on_completion(
    std::shared_ptr<yaw_align_server::srv::AlignYaw::Response> response) override;

private:
  int retries_{0};
  int max_retries_{3};
};

}  // namespace nav2_align_yaw_bt_plugin

#endif  // NAV2_ALIGN_YAW_BT_PLUGIN__ALIGN_YAW_SERVICE_HPP_
