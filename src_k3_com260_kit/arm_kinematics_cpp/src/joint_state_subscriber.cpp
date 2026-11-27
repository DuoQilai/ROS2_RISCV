#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("joint_state_subscriber");
  auto subscription = node->create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10, [node](const sensor_msgs::msg::JointState &message) {
        if (message.name.size() != message.position.size()) {
          RCLCPP_WARN(node->get_logger(), "关节名称与位置数量不一致");
          return;
        }
        for (size_t i = 0; i < message.name.size(); ++i)
          RCLCPP_INFO(node->get_logger(), "%s: %.3f rad", message.name[i].c_str(), message.position[i]);
      });
  rclcpp::spin(node);
  rclcpp::shutdown();
}
