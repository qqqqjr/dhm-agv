//
// Copyright (c) 2022 ECOVACS
//
// Use of this source code is governed by a MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT
//

#pragma once

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud.hpp>

#include <string>
#include <memory>

#include "common/scripts.h"
#include "drivers/msg.h"
#include "filters/ismoother.h"
#include "filters/outlierfilter.h"

struct NodeAttribute {
    std::string topic;
    int queue_size;
    std::string frame_id;
    bool use_polar_coordinates;
    bool use_cartesian_cooridnates;
};

class Node : public rclcpp::Node {
public:
    static std::shared_ptr<Node> Create(const NodeAttribute &attribute);
    ~Node();

#ifdef SDK_TEST
    void HandleRawData(const LScan &scan);
#endif

    void HandleFilteredData(const LScan &scan);

private:
    Node(const std::string &frame_id, bool is_scan);
    bool Init(const std::string &topic, uint32_t queue_size);

private:
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr publisher_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud>::SharedPtr pointcloud_publisher_;

#ifdef SDK_TEST
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr tst_publisher_;
#endif

    std::string frame_id_;
    bool is_scan_;
};
