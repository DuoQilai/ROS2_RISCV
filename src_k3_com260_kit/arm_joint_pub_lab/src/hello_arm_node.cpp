#include <chrono>
#include <cmath>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("hello_arm");
  auto publisher = node->create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
  sensor_msgs::msg::JointState message;
  message.name = {"joint1", "joint2", "joint3", "finger1_joint", "finger2_joint"};
  message.position.assign(5, 0.0);
  double joint2 = 0.0;
  bool forward = true;
  RCLCPP_INFO(node->get_logger(), "HelloArmNode 已启动 — 欢迎来到ROS2机械臂编程世界！");
  auto timer = node->create_wall_timer(std::chrono::milliseconds(100), [&] {
    message.header.stamp = node->now();
    joint2 += forward ? 0.02 : -0.02;
    if (joint2 > 1.5) forward = false;
    else if (joint2 < -1.5) forward = true;
    const double finger = forward ? 0.02 : -0.02;
    message.position = {0.0, joint2, joint2 * 0.5, finger, -finger};
    publisher->publish(message);
    RCLCPP_INFO(node->get_logger(), "关节角度 — joint1: %.3f, joint2: %.3f, joint3: %.3f",
                message.position[0], message.position[1], message.position[2]);
  });
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
