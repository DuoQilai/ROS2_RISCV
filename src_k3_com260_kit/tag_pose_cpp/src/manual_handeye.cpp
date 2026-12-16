#include <iostream>
#include <opencv2/calib3d.hpp>
#include <opencv2/core/affine.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

cv::Affine3d pose(const geometry_msgs::msg::Transform &msg)
{
  tf2::Transform tf;
  tf2::fromMsg(msg, tf);
  cv::Matx33d r;
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) r(i, j) = tf.getBasis()[i][j];
  const auto &p = msg.translation;
  return cv::Affine3d(r, cv::Vec3d(p.x, p.y, p.z));
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("manual_handeye");
  tf2_ros::Buffer tf(node->get_clock());
  tf2_ros::TransformListener listener(tf);
  std::vector<cv::Mat> arm_r, arm_t, tag_r, tag_t;
  cv::Affine3d base_from_camera;
  std::string line;
  while (rclcpp::ok()) {
    std::cout << "Enter at settled pose " << arm_r.size() + 1 << " (q to exit)" << std::endl;
    if (!std::getline(std::cin, line) || line == "q") break;
    try {
      auto tag = tf.lookupTransform("camera_link", "aruco_1", tf2::TimePointZero);
      rclcpp::Time stamp(tag.header.stamp);
      if ((node->now() - stamp).seconds() > 1.0) {
        std::cerr << "Stale marker. Retry this pose." << std::endl;
        continue;
      }
      auto tool = tf.lookupTransform("base_link", "gripper_centor_link", stamp,
                                     rclcpp::Duration::from_seconds(1));
      auto base_from_tool = pose(tool.transform);
      auto camera_from_tag = pose(tag.transform);
      if (arm_r.size() == 17) {
        auto center = base_from_camera * camera_from_tag.translation();
        std::cout << "Pose 18: " << center << " m, error = "
                  << 1000 * cv::norm(center - base_from_tool.translation()) << " mm" << std::endl;
        break;
      }
      auto tool_from_base = base_from_tool.inv();
      arm_r.emplace_back(tool_from_base.rotation());
      arm_t.emplace_back(tool_from_base.translation());
      tag_r.emplace_back(camera_from_tag.rotation());
      tag_t.emplace_back(camera_from_tag.translation());
      std::cout << "Sample " << arm_r.size() << ": " << camera_from_tag.translation() << " m" << std::endl;
      if (arm_r.size() == 17) {
        cv::Matx33d r;
        cv::Vec3d t;
        cv::calibrateHandEye(arm_r, arm_t, tag_r, tag_t, r, t, cv::CALIB_HAND_EYE_DANIILIDIS);
        base_from_camera = cv::Affine3d(r, t);
        std::cout << "Camera to base:\n" << base_from_camera.matrix << std::endl;
      }
    } catch (const tf2::TransformException &e) {
      std::cerr << e.what() << "\nRetry this pose." << std::endl;
    }
  }
  rclcpp::shutdown();
}
