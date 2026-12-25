#include <memory>
#include <iostream>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <geometry_msgs/msg/twist.hpp>

class Turtle : public rclcpp::Node {
public:
    Turtle() : Node("turtle") {
        // 线速度 单位: m/s; 角速度 单位: rad/s
        linear_speed_limit_ = 1.0;
        angular_speed_limit_ = 2.0;

        // 声明并读取参数 robot（可选值: turtlesim / 其他如 turtlebot3）
        this->declare_parameter<std::string>("robot", "turtlesim");
        robot_simulation_ = this->get_parameter("robot").as_string();

        if (robot_simulation_ == "turtlesim") {
            // 小乌龟
            turtle_topic_ = "/turtle1/cmd_vel";
        } else {
            // turtlebot3
            turtle_topic_ = "/cmd_vel";
            linear_speed_limit_ = 0.22;
            angular_speed_limit_ = 2.0;
        }

        RCLCPP_INFO(this->get_logger(),
                    "robot_simulation: %s  turtle_topic: %s",
                    robot_simulation_.c_str(), turtle_topic_.c_str());

        pub_ = this->create_publisher<geometry_msgs::msg::Twist>(turtle_topic_, 1);
        sub_ = this->create_subscription<sensor_msgs::msg::Joy>(
            "joy", 10, std::bind(&Turtle::callback, this, std::placeholders::_1));
    }

private:
    void callback(const sensor_msgs::msg::Joy::SharedPtr joy_msg) {
        geometry_msgs::msg::Twist twist;
        twist.linear.x = joy_msg->axes[1] * linear_speed_limit_;
        twist.angular.z = joy_msg->axes[3] * angular_speed_limit_;
        RCLCPP_INFO(this->get_logger(), "linear: %.3f angular: %.3f",
                    twist.linear.x, twist.angular.z);
        pub_->publish(twist);
    }

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_;
    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr sub_;

    double linear_speed_limit_;
    double angular_speed_limit_;
    std::string robot_simulation_;
    std::string turtle_topic_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<Turtle>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
