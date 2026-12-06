// Copyright 2026 Yadunund Vijay
// SPDX-License-Identifier: Apache-2.0

// The standalone bridge: the component library's node, composed at link time
// and spun by the callback-group events executor.

#include <algorithm>
#include <cstddef>
#include <cstdlib>
#include <thread>

#include <rclcpp/rclcpp.hpp>

#include "rerun_ros_bridge/rerun_bridge.hpp"

int main(int argc, char * argv[])
{
  auto args = rclcpp::init_and_remove_ros_arguments(argc, argv);
  rclcpp::NodeOptions options;
  options.arguments(args);
  {
    auto node = rerun_ros_bridge::make_rerun_bridge(options);
    // One thread per callback group unless RERUN_BRIDGE_THREADS says otherwise: a
    // mutually exclusive group runs one callback at a time, so more threads than
    // groups would idle, and the executor's own default is one per core.
    size_t groups = 0;
    node->get_node_base_interface()->for_each_callback_group(
      [&groups](rclcpp::CallbackGroup::SharedPtr group) {
        // Groups left out of the executor hold subscriptions that timers take from.
        if (group->automatically_add_to_executor_with_node()) {
          ++groups;
        }
      });
    size_t threads =
      std::clamp<size_t>(groups, 1, std::max<size_t>(1, std::thread::hardware_concurrency()));
    if (const char * env = std::getenv("RERUN_BRIDGE_THREADS")) {
      const long requested = std::atol(env);
      if (requested > 0) {
        threads = static_cast<size_t>(requested);
      } else {
        RCLCPP_WARN(node->get_logger(), "Ignoring RERUN_BRIDGE_THREADS='%s'", env);
      }
    }
    RCLCPP_INFO(node->get_logger(), "Spinning %zu threads for %zu callback groups", threads,
      groups);
    // The executor lets go of the node when it is destroyed, and has already done
    // so by the time spin() returns on shutdown.
    rclcpp::executors::EventsCBGExecutor exec(rclcpp::ExecutorOptions(), threads);
    exec.add_node(node);
    exec.spin();
  }
  rclcpp::shutdown();
  return 0;
}
