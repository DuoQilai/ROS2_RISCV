#include <chrono>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("tf2_listener");
  auto buffer = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  tf2_ros::TransformListener listener(*buffer);
  auto timer = node->create_wall_timer(std::chrono::milliseconds(100), [&] {
    try {
      const auto transform = buffer->lookupTransform("base_link", "tool0", tf2::TimePointZero,
                                                     tf2::durationFromSec(1.0));
      const auto &p = transform.transform.translation;
      RCLCPP_INFO(node->get_logger(), "末端位置: (%.3f, %.3f, %.3f)", p.x, p.y, p.z);
    } catch (const tf2::TransformException &error) {
      RCLCPP_WARN(node->get_logger(), "无法获取变换: %s", error.what());
    }
  });
  rclcpp::spin(node);
  rclcpp::shutdown();
}
