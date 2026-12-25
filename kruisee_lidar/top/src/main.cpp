//
// Copyright (c) 2022 ECOVACS
//
// Use of this source code is governed by a MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT
//

#include <rclcpp/rclcpp.hpp>

#include <memory>
#include <string>
#include <iostream>

#include "common/loader.h"
#include "common/scripts.h"
#include "common/configurator.h"
#include "drivers/uart.h"
#include "drivers/ethernet.h"
#include "drivers/lidar.h"
#include "filters/outlierfilter.h"
#include "filters/smoother.h"

#include "sdkcore.h"

#include "node.hpp"
#include "err.h"

namespace {

bool GetNodeAttribute(rclcpp::Node &nh, NodeAttribute &attribute, std::string &sdk_core_path)
{
    nh.declare_parameter<std::string>("sdk_core_path", "");
    nh.declare_parameter<std::string>("topic", "scan");
    nh.declare_parameter<int>("queue_size", 10);
    nh.declare_parameter<std::string>("frame_id", "laser");
    nh.declare_parameter<bool>("use_cartesian_cooridnates", false);
    nh.declare_parameter<bool>("use_polar_coordinates", true);

    if (!nh.get_parameter("sdk_core_path", sdk_core_path) || sdk_core_path.empty()) {
        std::cerr << "Failed to load sdk core path" << std::endl;
        return false;
    }

    if (!nh.get_parameter("topic", attribute.topic)) {
        std::cerr << "Failed to load ros topic name" << std::endl;
        return false;
    }

    if (!nh.get_parameter("queue_size", attribute.queue_size)) {
        std::cerr << "Failed to load ros topic queue size value" << std::endl;
        return false;
    }

    if (attribute.queue_size < 0) {
        std::cerr << "Illegal data value" << std::endl;
        return false;
    }

    if (!nh.get_parameter("frame_id", attribute.frame_id)) {
        std::cerr << "Failed to load ros topic frame id" << std::endl;
        return false;
    }

    if (!nh.get_parameter("use_cartesian_cooridnates", attribute.use_cartesian_cooridnates)) {
        std::cerr << "Failed to load use_cartesian_cooridnates flag" << std::endl;
        return false;
    }

    if (!nh.get_parameter("use_polar_coordinates", attribute.use_polar_coordinates)) {
        std::cerr << "Failed to load use_polar_coordinates flag" << std::endl;
        return false;
    }

    if (!(attribute.use_polar_coordinates ^ attribute.use_cartesian_cooridnates)) {
        std::cerr << "The pointcloud type is not set or set twice" << std::endl;
        return false;
    }

    return true;
}

// Predefined SDK CORE config file path
const std::string kSDKCOREConfigDefaultPath{ SDK_CFG_FILES_DIR };

} // namespace

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    // Create a temporary node for parameter loading
    auto temp_node = std::make_shared<rclcpp::Node>("__kruisee_lidar_param_loader");

    std::string sdk_core_path;
    NodeAttribute attribute;
    if (!GetNodeAttribute(*temp_node, attribute, sdk_core_path)) {
        std::cerr << "Failed to get ros node attribute" << std::endl;
        rclcpp::shutdown();
        return ERR_INVALID_ARGS;
    }

    auto sdkcore = SdkCore::Create(
        std::vector<std::string>{ kSDKCOREConfigDefaultPath, sdk_core_path + "/config" },
        CFG_FILE);
    if (sdkcore == nullptr) {
        std::cout << "Failed to create sdk core" << std::endl;
        rclcpp::shutdown();
        return ERR_NOT_LAUNCH;
    }

    auto node = Node::Create(attribute);
    if (node == nullptr) {
        std::cerr << "Failed to create ROS Node" << std::endl;
        rclcpp::shutdown();
        return ERR_NOT_MEMORY;
    }

#ifdef SDK_TEST
    sdkcore->RegisterDataDistributor(SdkCore::Raw,
        std::bind(&Node::HandleRawData, node.get(), std::placeholders::_1));
#endif

    sdkcore->RegisterDataDistributor(SdkCore::Filtered,
        std::bind(&Node::HandleFilteredData, node.get(), std::placeholders::_1));

    sdkcore->Run();

    rclcpp::spin(node);
    rclcpp::shutdown();
    return NO_ERROR;
}
