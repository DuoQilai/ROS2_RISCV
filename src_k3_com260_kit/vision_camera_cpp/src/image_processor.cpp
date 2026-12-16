#include "camera.hpp"

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("image_processor");
  auto gray_pub = node->create_publisher<Image>("/image_gray", 10);
  auto edge_pub = node->create_publisher<Image>("/image_edges", 10);
  auto sub = node->create_subscription<Image>("/image_raw", 10, [&](Image::ConstSharedPtr msg) {
    auto frame = cv_bridge::toCvShare(msg, "bgr8");
    cv::Mat gray, edges;
    cv::cvtColor(frame->image, gray, cv::COLOR_BGR2GRAY);
    cv::Canny(gray, edges, 50, 150);
    gray_pub->publish(*cv_bridge::CvImage(msg->header, "mono8", gray).toImageMsg());
    edge_pub->publish(*cv_bridge::CvImage(msg->header, "mono8", edges).toImageMsg());
    RCLCPP_INFO_THROTTLE(node->get_logger(), *node->get_clock(), 1000,
      "gray=%.1f edge pixels=%d", cv::mean(gray)[0], cv::countNonZero(edges));
  });
  rclcpp::spin(node);
  rclcpp::shutdown();
}
