// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <event_detector/common.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

namespace event_detector_operator_plugin {

namespace ami = application_manager_interfaces;
namespace ed = event_detector;

// ROS message typedefs
using StampedEgoData = ed::Stamped<perception_msgs::msg::EgoData>;
using StampedPoseMsg = ed::Stamped<geometry_msgs::msg::PoseStamped>;

}  // namespace event_detector_operator_plugin