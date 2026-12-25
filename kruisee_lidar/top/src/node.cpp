//
// Copyright (c) 2022 ECOVACS
//
// Use of this source code is governed by a MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT
//

#include "node.hpp"
#include "filters/trailingfilter.h"

#include <sensor_msgs/msg/point_cloud.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <assert.h>

#include <map>
#include <algorithm>

Node::Node(const std::string &frame_id, bool is_scan)
    : rclcpp::Node("kruisee_lidar_node"), frame_id_(frame_id), is_scan_(is_scan) {}

Node::~Node() {}

std::shared_ptr<Node> Node::Create(const NodeAttribute &attribute)
{
    if (!(attribute.use_polar_coordinates ^ attribute.use_cartesian_cooridnates)) {
        std::cerr << "The point cloud output setting is not set or set twice" << std::endl;
        return nullptr;
    }

    std::shared_ptr<Node> node(new Node(attribute.frame_id, attribute.use_polar_coordinates));
    if (node == nullptr)
        return nullptr;

    if (!node->Init(attribute.topic, attribute.queue_size))
        return nullptr;

    return node;
}

bool Node::Init(const std::string &topic, uint32_t queue_size)
{
    if (is_scan_) {
        publisher_ = this->create_publisher<sensor_msgs::msg::LaserScan>(topic, queue_size);
    } else {
        pointcloud_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud>(topic, queue_size);
    }

#ifdef SDK_TEST
    tst_publisher_ = this->create_publisher<sensor_msgs::msg::LaserScan>("/orig", queue_size);
#endif

    return true;
}

#ifdef SDK_TEST
void Node::HandleRawData(const LScan &scan)
{
    auto orig = sensor_msgs::msg::LaserScan();
    orig.header.frame_id = frame_id_;
    orig.header.stamp = this->now();
    orig.angle_increment = scan.angle_increment;
    orig.angle_min = scan.min_angle;
    orig.angle_max = scan.max_angle;
    orig.range_min = scan.min_range;
    orig.range_max = scan.max_range;

    orig.ranges.resize(scan.ranges.size());
    orig.intensities.resize(scan.intensities.size());
    for (size_t i = 0; i < scan.ranges.size(); i++) {
        orig.ranges[i] = scan.ranges[i];
        orig.intensities[i] = scan.intensities[i];
    }

    tst_publisher_->publish(orig);
}
#endif

void Node::HandleFilteredData(const LScan &scan)
{
    auto orig = sensor_msgs::msg::LaserScan();
    orig.header.frame_id = frame_id_;
    orig.header.stamp = this->now();
    orig.angle_increment = scan.angle_increment;
    orig.angle_min = scan.min_angle;
    orig.angle_max = scan.max_angle;
    orig.range_min = scan.min_range;
    orig.range_max = scan.max_range;

    orig.ranges.resize(scan.ranges.size());
    orig.intensities.resize(scan.intensities.size());
    for (size_t i = 0; i < scan.ranges.size(); i++) {
        orig.ranges[i] = scan.ranges[i];
        orig.intensities[i] = scan.intensities[i];
    }

    publisher_->publish(orig);
}
