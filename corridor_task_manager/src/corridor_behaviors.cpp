// Corridor task behaviors — implementation.
// Mirrors nav2_bt_client/navigation_behaviors.cpp, extended for the aisle flow.

#include "corridor_behaviors.h"

#include <chrono>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>


// --------------------------------------------------------------------------- //
// SETTASK
// --------------------------------------------------------------------------- //
SetTask::SetTask(const std::string& name, const BT::NodeConfig& config) :
    BT::SyncActionNode(name, config)
{
    std::cout << "[" << this->name() << "] Initialized" << std::endl;
}

BT::NodeStatus SetTask::tick()
{
    std::string task_file;
    const auto result = config().blackboard->get("task_file", task_file);
    if (!result) {
        std::cerr << "[" << this->name() << "] task_file not on blackboard." << std::endl;
        return BT::NodeStatus::FAILURE;
    }

    try {
        YAML::Node tasks = YAML::LoadFile(task_file);
        if (tasks.size() == 0) {
            std::cerr << "[" << this->name() << "] No tasks found." << std::endl;
            return BT::NodeStatus::FAILURE;
        }
        std::cout << "[" << this->name() << "] Found " << tasks.size() << " tasks." << std::endl;

        std::vector<std::string> task_names{};
        std::map<std::string, Pose> task_poses{};
        for (YAML::const_iterator it = tasks.begin(); it != tasks.end(); ++it) {
            const auto name = it->first.as<std::string>();
            task_names.push_back(name);
            const Pose pose = it->second.as<Pose>();
            task_poses.emplace(name, pose);
        }
        setOutput("task_list", task_names);
        setOutput("task_targets", task_poses);
    } catch (YAML::Exception const& e) {
        std::cerr << "Couldn't load tasks file: " << task_file
                  << ". Error: " << e.what() << std::endl;
        return BT::NodeStatus::FAILURE;
    }

    return BT::NodeStatus::SUCCESS;
}

BT::PortsList SetTask::providedPorts()
{
    return { BT::OutputPort<std::vector<std::string>>("task_list"),
             BT::OutputPort<std::map<std::string, Pose>>("task_targets") };
}


// --------------------------------------------------------------------------- //
// FOREACHTASK (custom control node; behaviortree_cpp 4.9.1 has no built-in
// ForEach). Iterates the `items` container, writing the current element to the
// `value` port before ticking the single child once per element.
// --------------------------------------------------------------------------- //
ForEachTask::ForEachTask(const std::string& name, const BT::NodeConfig& config) :
    BT::ControlNode(name, config)
{
    std::cout << "[" << this->name() << "] Initialized" << std::endl;
}

BT::NodeStatus ForEachTask::tick()
{
    if (children().size() != 1) {
        std::cerr << "[" << this->name() << "] expects exactly 1 child." << std::endl;
        return BT::NodeStatus::FAILURE;
    }

    if (status() == BT::NodeStatus::IDLE) {
        auto items = getInput<std::vector<std::string>>("items");
        if (!items) {
            std::cerr << "[" << this->name() << "] Missing 'items' input." << std::endl;
            return BT::NodeStatus::FAILURE;
        }
        items_ = items.value();
        index_ = 0;
        if (items_.empty()) {
            return BT::NodeStatus::SUCCESS;
        }
        setStatus(BT::NodeStatus::RUNNING);
    }

    // Feed current element to the child via the `value` port (remapped to {task}).
    setOutput("value", items_.at(index_));

    BT::NodeStatus child_status = child(0)->executeTick();
    if (child_status == BT::NodeStatus::RUNNING) {
        return BT::NodeStatus::RUNNING;
    }
    if (child_status == BT::NodeStatus::FAILURE) {
        return BT::NodeStatus::FAILURE;
    }

    // Child succeeded -> advance to next element.
    ++index_;
    if (index_ >= items_.size()) {
        return BT::NodeStatus::SUCCESS;
    }
    return BT::NodeStatus::RUNNING;
}

void ForEachTask::halt()
{
    index_ = 0;
    BT::ControlNode::halt();
}

BT::PortsList ForEachTask::providedPorts()
{
    return { BT::InputPort<std::vector<std::string>>("items"),
             BT::OutputPort<std::string>("value") };
}


// --------------------------------------------------------------------------- //
// ADAPTGOAL
// --------------------------------------------------------------------------- //
AdaptGoal::AdaptGoal(const std::string& name, const BT::NodeConfig& config,
                     rclcpp::Node::SharedPtr node_ptr) :
    BT::StatefulActionNode(name, config), node_ptr_{node_ptr}
{
    std::cout << "[" << this->name() << "] Initialized" << std::endl;
}

BT::NodeStatus AdaptGoal::onStart()
{
    if (!node_ptr_) {
        std::cerr << "[" << this->name() << "] ROS2 node not registered." << std::endl;
        return BT::NodeStatus::FAILURE;
    }

    auto task = getInput<std::string>("task");
    auto task_targets = getInput<std::map<std::string, Pose>>("task_targets");
    if (!task || !task_targets) {
        std::cerr << "[" << this->name() << "] Missing task/task_targets input." << std::endl;
        return BT::NodeStatus::FAILURE;
    }

    Pose target;
    try {
        target = task_targets.value().at(task.value());
    } catch (const std::out_of_range&) {
        std::cerr << "[" << this->name() << "] Task '" << task.value()
                  << "' not in task_targets." << std::endl;
        return BT::NodeStatus::FAILURE;
    }

    if (!client_ptr_) {
        client_ptr_ = node_ptr_->create_client<AdaptGoalSrv>("adapt_goal");
    }
    if (!client_ptr_->wait_for_service(std::chrono::seconds(5))) {
        std::cerr << "[" << this->name() << "] /adapt_goal service not available." << std::endl;
        return BT::NodeStatus::FAILURE;
    }

    auto req = std::make_shared<AdaptGoalSrv::Request>();
    req->target.header.frame_id = "map";
    req->target.pose.position.x = target.x;
    req->target.pose.position.y = target.y;
    tf2::Quaternion q;
    q.setRPY(0, 0, target.theta);
    q.normalize();
    req->target.pose.orientation = tf2::toMsg(q);

    future_ = client_ptr_->async_send_request(req);
    std::cout << "[" << this->name() << "] Sent adapt_goal for '" << task.value() << "'" << std::endl;
    return BT::NodeStatus::RUNNING;
}

BT::NodeStatus AdaptGoal::onRunning()
{
    if (!future_.valid()) {
        return BT::NodeStatus::RUNNING;
    }
    if (future_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
        return BT::NodeStatus::RUNNING;
    }

    auto resp = future_.get();
    if (!resp) {
        std::cerr << "[" << this->name() << "] adapt_goal returned empty response." << std::endl;
        return BT::NodeStatus::FAILURE;
    }

    const double nav_yaw = tf2::getYaw(resp->nav_goal.pose.orientation);
    const double exit_yaw = tf2::getYaw(resp->exit_pose.pose.orientation);
    const double corridor_heading =
        std::atan2(resp->corridor_dir.y, resp->corridor_dir.x);

    setOutput("nav_goal", Pose{resp->nav_goal.pose.position.x,
                               resp->nav_goal.pose.position.y, nav_yaw});
    setOutput("exit_goal", Pose{resp->exit_pose.pose.position.x,
                                resp->exit_pose.pose.position.y, exit_yaw});
    setOutput("in_block", resp->in_block);
    setOutput("corridor_heading", corridor_heading);
    setOutput("block_id", resp->block_id);
    setOutput("approach_margin", static_cast<double>(resp->approach_margin));

    std::cout << "[" << this->name() << "] in_block=" << resp->in_block
              << " nav_goal=(" << resp->nav_goal.pose.position.x << ","
              << resp->nav_goal.pose.position.y << ")" << std::endl;
    return BT::NodeStatus::SUCCESS;
}

BT::PortsList AdaptGoal::providedPorts()
{
    return { BT::InputPort<std::string>("task"),
             BT::InputPort<std::map<std::string, Pose>>("task_targets"),
             BT::OutputPort<Pose>("nav_goal"),
             BT::OutputPort<Pose>("exit_goal"),
             BT::OutputPort<bool>("in_block"),
             BT::OutputPort<double>("corridor_heading"),
             BT::OutputPort<std::string>("block_id"),
             BT::OutputPort<double>("approach_margin") };
}


// --------------------------------------------------------------------------- //
// GOTOPOSE
// --------------------------------------------------------------------------- //
GoToPose::GoToPose(const std::string& name, const BT::NodeConfig& config,
                   rclcpp::Node::SharedPtr node_ptr) :
    BT::StatefulActionNode(name, config), node_ptr_{node_ptr} {}

BT::NodeStatus GoToPose::onStart() {
    if (!node_ptr_) {
        std::cout << "ROS2 node not registered via init() method" << std::endl;
        return BT::NodeStatus::FAILURE;
    }

    auto target_pose = getInput<Pose>("goal");
    if (!target_pose) {
        std::cerr << "[" << this->name() << "] Couldn't get goal!" << std::endl;
        return BT::NodeStatus::FAILURE;
    }

    using namespace std::placeholders;
    auto send_goal_options =
        rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
    send_goal_options.result_callback =
        std::bind(&GoToPose::result_callback, this, _1);
    client_ptr_ = rclcpp_action::create_client<NavigateToPose>(
        node_ptr_, "/navigate_to_pose");

    auto goal_msg = NavigateToPose::Goal();
    goal_msg.pose.header.frame_id = "map";
    goal_msg.pose.pose.position.x = target_pose.value().x;
    goal_msg.pose.pose.position.y = target_pose.value().y;
    tf2::Quaternion q;
    q.setRPY(0, 0, target_pose.value().theta);
    q.normalize();
    goal_msg.pose.pose.orientation = tf2::toMsg(q);

    done_flag_ = false;
    client_ptr_->async_send_goal(goal_msg, send_goal_options);
    std::cout << "[" << this->name() << "] Sent goal message" << std::endl;
    return BT::NodeStatus::RUNNING;
}

BT::NodeStatus GoToPose::onRunning() {
    if (done_flag_) {
        if (nav_result_ == rclcpp_action::ResultCode::SUCCEEDED) {
            std::cout << "[" << this->name() << "] Goal reached" << std::endl;
            return BT::NodeStatus::SUCCESS;
        } else {
            std::cout << "[" << this->name() << "] Failed to reach goal" << std::endl;
            return BT::NodeStatus::FAILURE;
        }
    }
    return BT::NodeStatus::RUNNING;
}

BT::PortsList GoToPose::providedPorts() {
    return { BT::InputPort<Pose>("goal") };
}

void GoToPose::result_callback(const GoalHandleNav::WrappedResult& result) {
    if (result.result) {
        done_flag_ = true;
        nav_result_ = result.code;
    }
}


// --------------------------------------------------------------------------- //
// FOLLOWCORRIDOR
// --------------------------------------------------------------------------- //
FollowCorridor::FollowCorridor(const std::string& name, const BT::NodeConfig& config,
                               rclcpp::Node::SharedPtr node_ptr) :
    BT::StatefulActionNode(name, config), node_ptr_{node_ptr}
{
    std::cout << "[" << this->name() << "] Initialized" << std::endl;
}

BT::NodeStatus FollowCorridor::onStart()
{
    if (!node_ptr_) {
        std::cerr << "[" << this->name() << "] ROS2 node not registered." << std::endl;
        return BT::NodeStatus::FAILURE;
    }

    auto heading = getInput<double>("corridor_heading");
    auto travel = getInput<double>("travel_distance");
    auto reverse = getInput<bool>("reverse");
    if (!heading || !travel || !reverse) {
        std::cerr << "[" << this->name() << "] Missing corridor inputs." << std::endl;
        return BT::NodeStatus::FAILURE;
    }

    if (!client_ptr_) {
        client_ptr_ = node_ptr_->create_client<FollowCorridorSrv>("follow_corridor");
    }
    if (!client_ptr_->wait_for_service(std::chrono::seconds(5))) {
        std::cerr << "[" << this->name() << "] /follow_corridor service not available." << std::endl;
        return BT::NodeStatus::FAILURE;
    }

    auto req = std::make_shared<FollowCorridorSrv::Request>();
    req->corridor_dir = heading.value();
    req->travel_distance = travel.value();
    req->reverse = reverse.value();

    future_ = client_ptr_->async_send_request(req);
    std::cout << "[" << this->name() << "] Sent follow_corridor (heading="
              << heading.value() << ", reverse=" << reverse.value() << ")" << std::endl;
    return BT::NodeStatus::RUNNING;
}

BT::NodeStatus FollowCorridor::onRunning()
{
    if (!future_.valid()) {
        return BT::NodeStatus::RUNNING;
    }
    if (future_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
        return BT::NodeStatus::RUNNING;
    }

    auto resp = future_.get();
    if (!resp) {
        std::cerr << "[" << this->name() << "] follow_corridor returned empty response." << std::endl;
        return BT::NodeStatus::FAILURE;
    }
    if (resp->success) {
        std::cout << "[" << this->name() << "] Corridor done: " << resp->message << std::endl;
        return BT::NodeStatus::SUCCESS;
    }
    std::cerr << "[" << this->name() << "] Corridor failed: " << resp->message << std::endl;
    return BT::NodeStatus::FAILURE;
}

BT::PortsList FollowCorridor::providedPorts()
{
    return { BT::InputPort<double>("corridor_heading"),
             BT::InputPort<double>("travel_distance"),
             BT::InputPort<bool>("reverse") };
}


// --------------------------------------------------------------------------- //
// ISINBLOCK
// --------------------------------------------------------------------------- //
IsInBlock::IsInBlock(const std::string& name, const BT::NodeConfig& config) :
    BT::SyncActionNode(name, config)
{
    std::cout << "[" << this->name() << "] Initialized" << std::endl;
}

BT::NodeStatus IsInBlock::tick()
{
    auto cond = getInput<bool>("cond");
    if (!cond) {
        std::cerr << "[" << this->name() << "] Missing cond input." << std::endl;
        return BT::NodeStatus::FAILURE;
    }
    return cond.value() ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

BT::PortsList IsInBlock::providedPorts()
{
    return { BT::InputPort<bool>("cond") };
}
