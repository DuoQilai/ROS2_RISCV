#include <chrono>
#include <cmath>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("arm_gripper");
  auto publisher = node->create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);
  sensor_msgs::msg::JointState message;
  message.name = {"arm_1_joint", "arm_2_joint", "arm_3_joint", "arm_4_joint",
                  "arm_5_joint", "arm_6_joint", "gripper_1_joint", "gripper_2_joint"};
  message.position.assign(8, 0.0);
  int cycle = 0;
  RCLCPP_INFO(node->get_logger(), "Using urdf with robot_state_publisher ...");
  auto timer = node->create_wall_timer(std::chrono::milliseconds(50), [&] {
    message.header.stamp = node->now();
    if (cycle < 100) {
      message.position[0] += 0.02;
      message.position[3] -= 0.015;
      message.position[6] += 0.0065;
      message.position[7] += 0.0065;
    } else if (cycle < 200) {
      message.position[0] -= 0.02;
      message.position[3] += 0.015;
      message.position[6] -= 0.0065;
      message.position[7] -= 0.0065;
    } else {
      cycle = 0;
    }
    ++cycle;
    publisher->publish(message);
  });
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
