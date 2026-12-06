// Copyright 2026 Yadunund Vijay
// SPDX-License-Identifier: Apache-2.0

#ifndef RERUN_ROS_BRIDGE__RERUN_BRIDGE_HPP_
#define RERUN_ROS_BRIDGE__RERUN_BRIDGE_HPP_

#include <memory>

#include <rclcpp/rclcpp.hpp>

namespace rerun_ros_bridge
{

/// The bridge node, for a process that runs it outside a component container.
/// Containers load the same class as the rerun_ros_bridge::RerunBridge component.
std::shared_ptr<rclcpp::Node> make_rerun_bridge(const rclcpp::NodeOptions & options);

}  // namespace rerun_ros_bridge

#endif  // RERUN_ROS_BRIDGE__RERUN_BRIDGE_HPP_
