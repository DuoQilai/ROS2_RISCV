#include "camera.hpp"
#include <opencv2/highgui.hpp>

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("image_viewer");
  const bool display = node->declare_parameter("display", false);
  auto info = node->create_subscription<CameraInfo>("/camera_info", 10,
    [&](CameraInfo::ConstSharedPtr m) {
      RCLCPP_INFO_ONCE(node->get_logger(), "K: fx=%.2f fy=%.2f cx=%.2f cy=%.2f",
                       m->k[0], m->k[4], m->k[2], m->k[5]);
    });
  auto sub = node->create_subscription<Image>("/image_raw", 10, [&](Image::ConstSharedPtr msg) {
    auto frame = cv_bridge::toCvShare(msg, "bgr8");
    RCLCPP_INFO_THROTTLE(node->get_logger(), *node->get_clock(), 1000,
      "%ux%u %s frame=%s", msg->width, msg->height, msg->encoding.c_str(), msg->header.frame_id.c_str());
    if (display) {
      cv::imshow("Image", frame->image);
      if (cv::waitKey(1) == 27) rclcpp::shutdown();
    }
  });
  rclcpp::spin(node);
  if (display) cv::destroyAllWindows();
  if (rclcpp::ok()) rclcpp::shutdown();
}
