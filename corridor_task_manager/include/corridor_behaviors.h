// Corridor task behaviors for AGV narrow-aisle / boxio orchestration.
// Mirrors nav2_bt_client/navigation_behaviors.h but adds the corridor flow.

#include <map>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "behaviortree_cpp/behavior_tree.h"
#include "yaml-cpp/yaml.h"
#include "corridor_task_manager/srv/adapt_goal.hpp"
#include "corridor_follow_server/srv/follow_corridor.hpp"

// Struct to keep a target pose (kept in blackboard for nav/corridor handoff).
struct Pose {
  double x;
  double y;
  double theta;
};

// YAML parsing template specialization for the Pose type (task list parsing).
namespace YAML {
    template<>
    struct convert<Pose> {
        static bool decode(const Node& node, Pose& pose) {
            if (!node.IsSequence() || node.size() != 3) {
                return false;
            }
            pose.x = node[0].as<double>();
            pose.y = node[1].as<double>();
            pose.theta = node[2].as<double>();
            return true;
        }
    };
}


// SETTASK: reads the task queue YAML into the blackboard.
class SetTask : public BT::SyncActionNode {
  public:
    SetTask(const std::string& name, const BT::NodeConfig& config);
    BT::NodeStatus tick() override;
    static BT::PortsList providedPorts();
};


// FOREACHTASK: custom control node (behaviortree_cpp 4.9.1 has no built-in
// ForEach). Iterates `items` (std::vector<std::string>) on the blackboard and
// sets `value` (current element) before ticking its single child once per item.
class ForEachTask : public BT::ControlNode {
  public:
    ForEachTask(const std::string& name, const BT::NodeConfig& config);
    BT::NodeStatus tick() override;
    void halt() override;
    static BT::PortsList providedPorts();

  private:
    std::vector<std::string> items_;
    size_t index_{0};
};


// ADAPTGOAL: calls the /adapt_goal service (goal_adapter) for one task target,
// writes nav_goal / exit_goal / in_block / corridor_heading to the blackboard.
class AdaptGoal : public BT::StatefulActionNode {
  public:
    using AdaptGoalSrv = corridor_task_manager::srv::AdaptGoal;
    using SrvClient = rclcpp::Client<AdaptGoalSrv>;
    using SrvFuture = rclcpp::Client<AdaptGoalSrv>::SharedFuture;

    AdaptGoal(const std::string& name, const BT::NodeConfig& config,
              rclcpp::Node::SharedPtr node_ptr);
    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override;
    void onHalted() override {}
    static BT::PortsList providedPorts();

  private:
    rclcpp::Node::SharedPtr node_ptr_;
    SrvClient::SharedPtr client_ptr_;
    SrvFuture future_;
};


// GOTOPOSE: wrapper around the nav2 `navigate_to_pose` action client.
class GoToPose : public BT::StatefulActionNode {
  public:
    using NavigateToPose = nav2_msgs::action::NavigateToPose;
    using GoalHandleNav = rclcpp_action::ClientGoalHandle<NavigateToPose>;

    bool done_flag_;
    rclcpp_action::ResultCode nav_result_;
    rclcpp::Node::SharedPtr node_ptr_;
    rclcpp_action::Client<NavigateToPose>::SharedPtr client_ptr_;

    GoToPose(const std::string& name, const BT::NodeConfig& config,
             rclcpp::Node::SharedPtr node_ptr);
    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override;
    void onHalted() override {}
    static BT::PortsList providedPorts();

    void result_callback(const GoalHandleNav::WrappedResult& result);
};


// FOLLOWCORRIDOR: calls the /follow_corridor service (corridor_follow_server)
// to drive into the aisle (centering follow). Synchronous-ish via future.
class FollowCorridor : public BT::StatefulActionNode {
  public:
    using FollowCorridorSrv = corridor_follow_server::srv::FollowCorridor;
    using SrvClient = rclcpp::Client<FollowCorridorSrv>;
    using SrvFuture = rclcpp::Client<FollowCorridorSrv>::SharedFuture;

    FollowCorridor(const std::string& name, const BT::NodeConfig& config,
                   rclcpp::Node::SharedPtr node_ptr);
    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override;
    void onHalted() override {}
    static BT::PortsList providedPorts();

  private:
    rclcpp::Node::SharedPtr node_ptr_;
    SrvClient::SharedPtr client_ptr_;
    SrvFuture future_;
};


// ISINBLOCK: condition node; SUCCESS iff the `cond` blackboard bool is true.
class IsInBlock : public BT::SyncActionNode {
  public:
    IsInBlock(const std::string& name, const BT::NodeConfig& config);
    BT::NodeStatus tick() override;
    static BT::PortsList providedPorts();
};
