#pragma once

#include <future>
#include "moveit_fk_ik_lab_cpp/runner.hpp"

template <class Service>
typename Service::Response::SharedPtr call_service(
    const rclcpp::Node::SharedPtr& node, const std::string& name,
    const std::shared_ptr<typename Service::Request>& request) {
  const auto wait = [](auto ready, const std::string& message) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
    while (!ready()) {
      moveit_lab::require(moveit_lab::running(), "Service wait interrupted");
      moveit_lab::require(std::chrono::steady_clock::now() < deadline, message);
    }
    moveit_lab::require(moveit_lab::running(), "Service wait interrupted");
  };
  auto client = node->create_client<Service>(name);
  wait([&] { return client->wait_for_service(std::chrono::milliseconds(100)); },
       "Service unavailable: " + name);
  auto future = client->async_send_request(request);
  wait([&] { return future.wait_for(std::chrono::milliseconds(100)) == std::future_status::ready; },
       "Service response timed out: " + name);
  return future.get();
}
