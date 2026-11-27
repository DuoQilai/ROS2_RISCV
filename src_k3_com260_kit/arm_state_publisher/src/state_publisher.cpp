#include <chrono>
#include <cmath>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("arm_state_publisher");
  auto publisher = node->create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
  sensor_msgs::msg::JointState message;
  message.name = {"joint1", "joint2", "joint3", "finger1_joint", "finger2_joint"};
  message.position.assign(5, 0.0);
  bool forward = true;
  double time = 0.0;
  RCLCPP_INFO(node->get_logger(), "ArmStatePublisher 已启动，正在发布关节状态...");
  auto timer = node->create_wall_timer(std::chrono::milliseconds(50), [&] {
    message.header.stamp = node->now();
    time += 0.05;
    message.position[0] = std::sin(time * 0.5);
    if (forward) {
      message.position[1] += 0.02;
      if (message.position[1] >= 1.5) forward = false;
    } else {
      message.position[1] -= 0.02;
      if (message.position[1] <= -1.5) forward = true;
    }
    message.position[2] = message.position[1] * 0.6;
    message.position[3] = 0.015 * std::sin(time * 1.5);
    message.position[4] = -message.position[3];
    publisher->publish(message);
  });
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
