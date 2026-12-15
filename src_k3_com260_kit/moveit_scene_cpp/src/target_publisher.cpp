#include <cmath>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <visualization_msgs/msg/marker.hpp>

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("pub_3d_target");
  const double rate = node->declare_parameter("rate", 20.0);
  const double speed = node->declare_parameter("speed", 1.5);
  geometry_msgs::msg::PoseStamped target;
  target.header.frame_id = node->declare_parameter("target_frame", "base_link");
  target.pose.orientation.w = 1;
  auto publisher = node->create_publisher<geometry_msgs::msg::PoseStamped>("target_pose", 5);
  auto markers = node->create_publisher<visualization_msgs::msg::Marker>("target_marker", 5);
  visualization_msgs::msg::Marker marker;
  marker.ns = "target_point"; marker.id = 0; marker.type = marker.SPHERE; marker.action = marker.ADD;
  marker.lifetime = rclcpp::Duration::from_seconds(1 / rate);
  marker.scale.x = marker.scale.y = marker.scale.z = 0.1;
  marker.color.r = marker.color.g = 1; marker.color.a = 0.8;
  double theta = 0;
  auto timer = rclcpp::create_timer(node, node->get_clock(), rclcpp::Duration::from_seconds(1 / rate), [&] {
    target.pose.position.x = 0.42 + 0.1 * std::abs(std::cos(theta));
    target.pose.position.z = 0.42 + 0.13 * std::abs(std::cos(theta));
    theta += speed / rate;
    target.header.stamp = node->now(); marker.header = target.header;
    marker.pose.position = target.pose.position;
    publisher->publish(target); markers->publish(marker);
  });
  rclcpp::spin(node);
  rclcpp::shutdown();
}
