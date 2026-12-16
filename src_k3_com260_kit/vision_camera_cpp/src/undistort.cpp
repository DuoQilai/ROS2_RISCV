#include "camera.hpp"
#include <opencv2/calib3d.hpp>
#include <yaml-cpp/yaml.h>

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("undistort");
  cv::Mat k, d;
  const auto path = node->declare_parameter<std::string>("calibration_file", "");
  if (!path.empty()) {
    auto data = YAML::LoadFile(path);
    k = cv::Mat(data["camera_matrix"]["data"].as<std::vector<double>>(), true).reshape(1, 3);
    d = cv::Mat(data["distortion_coefficients"]["data"].as<std::vector<double>>(), true);
  }
  auto info = node->create_subscription<CameraInfo>("/camera_info", 10, [&](CameraInfo::ConstSharedPtr m) {
    if (path.empty() && m->k[0] > 0) {
      k = cv::Mat(m->k, true).reshape(1, 3);
      d = cv::Mat(m->d, true);
    }
  });
  auto pub = node->create_publisher<Image>("/image_undistorted", 10);
  auto compare = node->create_publisher<Image>("/undistort_comparison", 10);
  auto sub = node->create_subscription<Image>("/image_raw", 10, [&](Image::ConstSharedPtr msg) {
    if (k.empty()) return;
    auto frame = cv_bridge::toCvShare(msg, "bgr8");
    cv::Mat fixed, pair;
    cv::undistort(frame->image, fixed, k, d);
    pub->publish(*cv_bridge::CvImage(msg->header, "bgr8", fixed).toImageMsg());
    cv::hconcat(frame->image, fixed, pair);
    compare->publish(*cv_bridge::CvImage(msg->header, "bgr8", pair).toImageMsg());
    RCLCPP_INFO_THROTTLE(node->get_logger(), *node->get_clock(), 1000,
      "fx=%.2f k1=%.5f mean change=%.2f", k.at<double>(0,0), d.empty() ? 0 : d.at<double>(0),
      cv::norm(frame->image, fixed, cv::NORM_L1) / (3 * fixed.total()));
  });
  rclcpp::spin(node);
  rclcpp::shutdown();
}
