#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <yaml-cpp/yaml.h>

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("calibration_tf_publisher");
  geometry_msgs::msg::TransformStamped tf;
  try {
    const auto data = YAML::LoadFile(node->declare_parameter<std::string>("calibration_file", ""));
    const auto params = data["parameters"];
    auto type = params["calibration_type"].as<std::string>();
    if (type != "eye_on_base" && type != "eye_in_hand") throw std::runtime_error("Unknown mounting");
    tf.header.frame_id = params[type == "eye_on_base" ? "robot_base_frame" : "robot_effector_frame"].as<std::string>();
    tf.child_frame_id = params["tracking_base_frame"].as<std::string>();
    const auto t = data["transform"]["translation"], r = data["transform"]["rotation"];
    auto &p = tf.transform.translation;
    p.x = t["x"].as<double>();
    p.y = t["y"].as<double>();
    p.z = t["z"].as<double>();
    auto &q = tf.transform.rotation;
    q.x = r["x"].as<double>();
    q.y = r["y"].as<double>();
    q.z = r["z"].as<double>();
    q.w = r["w"].as<double>();
    const double norm = q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
    if (!(std::abs(norm-1)<0.001) || !std::isfinite(p.x+p.y+p.z))
      throw std::runtime_error("Invalid transform");
  } catch (const std::exception &e) {
    RCLCPP_ERROR(node->get_logger(), "%s", e.what());
    return 1;
  }
  tf.header.stamp = node->now();
  tf2_ros::StaticTransformBroadcaster broadcaster(node);
  broadcaster.sendTransform(tf);
  RCLCPP_INFO(node->get_logger(), "%s -> %s", tf.header.frame_id.c_str(), tf.child_frame_id.c_str());
  rclcpp::spin(node);
  rclcpp::shutdown();
}
