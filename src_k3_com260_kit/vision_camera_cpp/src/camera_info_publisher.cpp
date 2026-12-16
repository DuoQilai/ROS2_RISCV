#include "camera.hpp"

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("camera_info_publisher");
  auto pub = node->create_publisher<CameraInfo>("/camera_info", 10);
  auto info = intrinsics();
  auto timer = node->create_wall_timer(std::chrono::seconds(1), [&] {
    info.header.stamp = node->now();
    pub->publish(info);
  });
  rclcpp::spin(node);
  rclcpp::shutdown();
}
