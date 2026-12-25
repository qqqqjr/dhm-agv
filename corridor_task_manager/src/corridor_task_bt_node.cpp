/*
 * Main behavior node for AGV corridor / boxio task orchestration.
 * Mirrors nav2_bt_client/src/nav2_bt_node.cpp.
 */

#include <chrono>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/xml_parsing.h"
#include "behaviortree_cpp/loggers/groot2_publisher.h"

#include "corridor_behaviors.h"

using namespace std::chrono_literals;

const std::string default_bt_xml_file =
    ament_index_cpp::get_package_share_directory("corridor_task_manager") + "/bt_xml/nav_tree.xml";
const std::string default_task_file =
    ament_index_cpp::get_package_share_directory("corridor_task_manager") + "/config/tasks.yaml";


class AutonomyNode : public rclcpp::Node {
    public:
        AutonomyNode() : Node("corridor_task_bt_node") {
            this->declare_parameter<std::string>("task_file", default_task_file);
            task_file_ = this->get_parameter("task_file").as_string();
            RCLCPP_INFO(this->get_logger(), "Using task file %s", task_file_.c_str());

            this->declare_parameter<std::string>("tree_xml_file", default_bt_xml_file);
            tree_xml_file_ = this->get_parameter("tree_xml_file").as_string();
        }

        void execute() {
            create_behavior_tree();

            const auto timer_period = 500ms;
            timer_ = this->create_wall_timer(
                timer_period,
                std::bind(&AutonomyNode::update_behavior_tree, this));

            rclcpp::spin(shared_from_this());
            rclcpp::shutdown();
        }

        void create_behavior_tree() {
            BT::BehaviorTreeFactory factory;
            factory.registerNodeType<SetTask>("SetTask");
            factory.registerNodeType<ForEachTask>("ForEachTask");
            factory.registerNodeType<AdaptGoal>("AdaptGoal", shared_from_this());
            factory.registerNodeType<GoToPose>("GoToPose", shared_from_this());
            factory.registerNodeType<FollowCorridor>("FollowCorridor", shared_from_this());
            factory.registerNodeType<IsInBlock>("IsInBlock");

            auto blackboard = BT::Blackboard::create();
            blackboard->set<std::string>("task_file", task_file_);
            tree_ = factory.createTreeFromFile(tree_xml_file_, blackboard);

            // Groot2 live view (port distinct from nav2's 1666/1667 and reference's 1668).
            publisher_ptr_ = std::make_unique<BT::Groot2Publisher>(tree_, 1669);
        }

        void update_behavior_tree() {
            BT::NodeStatus tree_status = tree_.tickOnce();
            if (tree_status == BT::NodeStatus::RUNNING) {
                return;
            }
            if (tree_status == BT::NodeStatus::SUCCESS) {
                RCLCPP_INFO(this->get_logger(), "Finished with status SUCCESS");
                timer_->cancel();
            } else if (tree_status == BT::NodeStatus::FAILURE) {
                RCLCPP_INFO(this->get_logger(), "Finished with status FAILURE");
                timer_->cancel();
            }
        }

        std::string tree_xml_file_;
        std::string task_file_;

        rclcpp::TimerBase::SharedPtr timer_;
        BT::Tree tree_;
        std::unique_ptr<BT::Groot2Publisher> publisher_ptr_;
};


int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<AutonomyNode>();
    node->execute();
    return 0;
}
