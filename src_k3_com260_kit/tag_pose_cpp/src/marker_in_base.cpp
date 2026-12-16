#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("marker_in_base");
  tf2_ros::Buffer buffer(node->get_clock());
  tf2_ros::TransformListener listener(buffer);
  auto timer = node->create_wall_timer(std::chrono::seconds(1), [&] {
    try {
      auto tf = buffer.lookupTransform("base_link", "aruco_1", tf2::TimePointZero);
      if ((node->now() - tf.header.stamp).seconds() > 1) return;
      auto p = tf.transform.translation;
      auto q = tf.transform.rotation;
      RCLCPP_INFO(node->get_logger(), "base_link: (%.4f, %.4f, %.4f) q=(%.4f, %.4f, %.4f, %.4f)",
                  p.x, p.y, p.z, q.x, q.y, q.z, q.w);
    } catch (const tf2::TransformException &e) {
      RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 5000, "%s", e.what());
    }
  });
  rclcpp::spin(node);
  rclcpp::shutdown();
}
