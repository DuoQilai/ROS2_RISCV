#include "camera.hpp"

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("image_tools");
  auto pub = node->create_publisher<Image>("/image_tools", 1);
  cv::TickMeter timer;
  timer.start();
  auto sub = node->create_subscription<Image>("/image_raw", 1, [&](Image::ConstSharedPtr msg) {
    auto frame = cv_bridge::toCvShare(msg, "bgr8");
    cv::Mat scaled, rotated, green;
    cv::resize(frame->image, scaled, {}, 0.75, 0.75);
    cv::Point2f center(scaled.cols / 2.f, scaled.rows / 2.f);
    auto rotation = cv::getRotationMatrix2D(center, 15, 1);
    cv::warpAffine(scaled, rotated, rotation, scaled.size());

    cv::inRange(rotated, cv::Scalar(0, 180, 0), cv::Scalar(60, 255, 60), green);
    auto box = cv::boundingRect(green);
    if (!box.empty()) {
      cv::rectangle(rotated, box, {200, 80, 0}, 2);
      cv::putText(rotated, "green", box.tl() - cv::Point(0, 5), 0, 0.55, {200, 80, 0}, 2);
    }
    timer.stop();
    cv::putText(rotated, cv::format("FPS: %.1f", timer.getFPS()), {10, 30}, 0, 0.7, {0, 110, 0}, 2);
    timer.start();
    pub->publish(*cv_bridge::CvImage(msg->header, "bgr8", rotated).toImageMsg());
  });
  rclcpp::spin(node);
  rclcpp::shutdown();
}
