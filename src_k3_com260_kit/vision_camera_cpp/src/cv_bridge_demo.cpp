#include "camera.hpp"

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("cv_bridge_demo");
  auto show = node->create_publisher<Image>("/image_show", 10);
  auto processed = node->create_publisher<Image>("/image_processed", 10);
  auto sub = node->create_subscription<Image>("/image_raw", 10, [&](Image::ConstSharedPtr msg) {
    auto frame = cv_bridge::toCvCopy(msg, "bgr8");
    cv::Mat gray;
    cv::cvtColor(frame->image, gray, cv::COLOR_BGR2GRAY);
    processed->publish(*cv_bridge::CvImage(msg->header, "mono8", gray).toImageMsg());
    cv::rectangle(frame->image, {30, 30}, {90, 100}, {0, 140, 255}, cv::FILLED);
    show->publish(*frame->toImageMsg());
  });
  rclcpp::spin(node);
  rclcpp::shutdown();
}
