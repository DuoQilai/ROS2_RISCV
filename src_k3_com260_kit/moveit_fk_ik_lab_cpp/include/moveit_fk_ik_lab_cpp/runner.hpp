#pragma once

#include <atomic>
#include <chrono>
#include <csignal>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit_msgs/action/move_group.hpp>
#include <moveit_msgs/action/execute_trajectory.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

namespace moveit_lab {
using MoveGroup = moveit::planning_interface::MoveGroupInterface;
static_assert(std::atomic_bool::is_always_lock_free);
inline std::atomic_bool interrupted{false};
inline std::atomic_bool executing{false};
inline void request_stop(int) { interrupted.store(true, std::memory_order_relaxed); }
inline bool running() { return rclcpp::ok() && !interrupted.load(std::memory_order_relaxed); }

inline void require(bool success, const std::string& message) {
  if (!success) throw std::runtime_error(message);
}

class SpinningNode {
 public:
  explicit SpinningNode(const char* name) {
    auto options = rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true);
    node = std::make_shared<rclcpp::Node>(name, options);
    stop_publisher_ = node->create_publisher<std_msgs::msg::String>("/trajectory_execution_event", 1);
    stop_timer_ = node->create_wall_timer(std::chrono::milliseconds(50), [this] {
      if (interrupted.load(std::memory_order_relaxed) && executing.load()) {
        std_msgs::msg::String event;
        event.data = "stop";
        stop_publisher_->publish(event);
      }
    });
    executor_.add_node(node);
    thread_ = std::thread([this] { executor_.spin(); });
  }
  ~SpinningNode() {
    executor_.cancel();
    thread_.join();
  }
  rclcpp::Node::SharedPtr node;

 private:
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr stop_publisher_;
  rclcpp::TimerBase::SharedPtr stop_timer_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread thread_;
};

template <class Task>
int run(int argc, char** argv, const char* name, Task task) {
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  interrupted.store(false, std::memory_order_relaxed);
  const auto previous_int = std::signal(SIGINT, request_stop);
  const auto previous_term = std::signal(SIGTERM, request_stop);
  int status = 0;
  try {
    SpinningNode session(name);
    task(session.node);
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    status = 1;
  }
  rclcpp::shutdown();
  std::signal(SIGINT, previous_int);
  std::signal(SIGTERM, previous_term);
  return interrupted.load(std::memory_order_relaxed) ? 130 : status;
}

inline MoveGroup make_group(const rclcpp::Node::SharedPtr& node, const std::string& name) {
  require(running(), "Interrupted before connecting to " + name);
  const auto wait = [&](const auto& client, const std::string& action) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
    while (!client->wait_for_action_server(std::chrono::milliseconds(100))) {
      require(running(), "Interrupted while connecting to " + action);
      require(std::chrono::steady_clock::now() < deadline, "MoveIt action unavailable: " + action);
    }
    require(running(), "Interrupted while connecting to " + action);
  };
  wait(rclcpp_action::create_client<moveit_msgs::action::MoveGroup>(node, "move_action"), "move_action");
  wait(rclcpp_action::create_client<moveit_msgs::action::ExecuteTrajectory>(node, "execute_trajectory"),
       "execute_trajectory");
  MoveGroup group(node, name, nullptr, rclcpp::Duration::from_seconds(30));
  require(running(), "Interrupted while connecting to " + name);
  require(group.startStateMonitor(10), "No complete joint state for " + name);
  group.setPoseReferenceFrame("base_link");
  return group;
}

template <class Trajectory>
moveit::core::MoveItErrorCode execute_plan(MoveGroup& group, const Trajectory& trajectory) {
  require(running(), "Interrupted before execution");
  struct ActiveExecution {
    ActiveExecution() { executing.store(true); }
    ~ActiveExecution() { executing.store(false); }
  } active;
  const auto result = group.execute(trajectory);
  require(running(), "Execution interrupted");
  return result;
}

inline void execute(MoveGroup& group, const std::string& description) {
  require(running(), "Interrupted before " + description);
  group.setStartStateToCurrentState();
  MoveGroup::Plan plan;
  const auto planned = group.plan(plan);
  require(static_cast<bool>(planned), "Planning failed for " + description + ": " + std::to_string(planned.val));
  const auto executed = execute_plan(group, plan);
  require(static_cast<bool>(executed), "Execution failed for " + description + ": " + std::to_string(executed.val));
  std::cout << description << '\n';
  require(running() && rclcpp::sleep_for(std::chrono::seconds(1)) && running(), "Interrupted after " + description);
}
}  // namespace moveit_lab
