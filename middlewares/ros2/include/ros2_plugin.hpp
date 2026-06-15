// SPDX-FileCopyrightText: 2026 ArcheBase
//
// SPDX-License-Identifier: MulanPSL-2.0

#ifndef ROS2_PLUGIN_HPP
#define ROS2_PLUGIN_HPP

#include <rclcpp/rclcpp.hpp>

#include <atomic>
#include <cstddef>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "ros2_subscription_wrapper.hpp"

namespace ros2_plugin {

class Ros2Plugin {
public:
  Ros2Plugin();
  ~Ros2Plugin();

  // Initialize the ROS2 plugin with JSON config
  // Config format: {"node_name": "optional_name", "namespace": "optional_ns"}
  bool init(const char* config_json);

  // Start spinning (create executor and start spinning)
  bool start();

  // Stop the plugin
  bool stop();

  // Stop per-recording producers/subscriptions while preserving initialized ROS2 state.
  bool stop_session();

  // Check if initialized
  bool is_initialized() const {
    return initialized_;
  }

  // Check if spinning
  bool is_running() const {
    return spinning_;
  }

  // Subscribe to a topic with a callback (default QoS)
  bool subscribe(
    const std::string& topic_name, const std::string& message_type, MessageCallback callback
  );

  // Subscribe to a topic with options (for depth compression)
  bool subscribe(
    const std::string& topic_name, const std::string& message_type, const SubscribeOptions& options,
    MessageCallback callback
  );

  // ABI v1.2 zero-copy subscribe: see SubscriptionManager::subscribe_v2.
  bool subscribe_v2(
    const std::string& topic_name, const std::string& message_type, const SubscribeOptions& options,
    MessageCallbackV2 callback
  );

  // Unsubscribe from a topic
  bool unsubscribe(const std::string& topic_name);

  // Get list of subscribed topics
  std::vector<std::string> get_subscribed_topics() const;

  // Return currently visible ROS2 topic/type metadata as JSON.
  std::string discover_topics_json() const;

  // Get the ROS2 node (for advanced usage)
  rclcpp::Node::SharedPtr get_node() {
    return node_;
  }

  // Executor thread count selected at start(); 0 before the executor is running.
  size_t get_executor_thread_count() const {
    return executor_thread_count_;
  }

private:
  bool ensure_subscription_manager();
  size_t resolve_executor_thread_count() const;

  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<SubscriptionManager> subscription_manager_;
  std::unique_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;
  std::thread executor_thread_;

  std::atomic<bool> initialized_;
  std::atomic<bool> spinning_;
  size_t configured_executor_threads_;
  size_t executor_thread_count_;
};

}  // namespace ros2_plugin

#endif  // ROS2_PLUGIN_HPP
