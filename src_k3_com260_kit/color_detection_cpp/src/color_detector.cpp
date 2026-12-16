#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

using Image = sensor_msgs::msg::Image;

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("color_detector");
  auto result = node->create_publisher<Image>("/detection/color_result", 10);
  auto preview = node->create_publisher<Image>("/color_preview", 1);
  auto mask_pub = node->create_publisher<Image>("/color_mask", 10);
  auto info = node->create_publisher<std_msgs::msg::String>("/detection/color_info", 10);
  node->declare_parameter("h_min", 35);
  node->declare_parameter("h_max", 85);
  node->declare_parameter("s_min", 50);
  node->declare_parameter("s_max", 255);
  node->declare_parameter("v_min", 50);
  node->declare_parameter("v_max", 255);
  auto value = [&](const char *name) { return double(node->get_parameter(name).as_int()); };
  const auto kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, {5,5});
  auto sub = node->create_subscription<Image>("/image_raw", 10, [&](Image::ConstSharedPtr msg) {
    auto frame = cv_bridge::toCvCopy(msg, "bgr8");
    cv::Mat hsv, mask;
    cv::cvtColor(frame->image, hsv, cv::COLOR_BGR2HSV);
    cv::inRange(hsv, cv::Scalar(value("h_min"), value("s_min"), value("v_min")),
                     cv::Scalar(value("h_max"), value("s_max"), value("v_max")), mask);
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);
    if (preview->get_subscription_count()) {
      cv::Mat binary, filtered, strip;
      cv::cvtColor(mask, binary, cv::COLOR_GRAY2BGR);
      cv::bitwise_and(frame->image, frame->image, filtered, mask);
      cv::hconcat(std::vector<cv::Mat>{frame->image, binary, filtered}, strip);
      cv::resize(strip, strip, {}, 0.5, 0.5, cv::INTER_AREA);
      preview->publish(*cv_bridge::CvImage(msg->header, "bgr8", strip).toImageMsg());
    }
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    std::ostringstream objects;
    int count = 0;
    for (const auto &c : contours) {
      const auto area = cv::contourArea(c);
      if (area < 500) continue;
      const auto box = cv::minAreaRect(c);
      cv::Point2f pts[4];
      box.points(pts);
      for (int i=0; i<4; ++i) cv::line(frame->image, pts[i], pts[(i+1)%4], {0,120,0}, 2);
      cv::circle(frame->image, box.center, 5, {0,0,255}, -1);
      objects << " center=" << box.center << " size=" << box.size
              << " angle=" << box.angle << " area=" << area;
      ++count;
    }
    std_msgs::msg::String text;
    text.data = "Detected " + std::to_string(count) + " objects";
    cv::putText(frame->image, text.data, {10,30}, 0, 0.7, {0,110,0}, 2);
    text.data += objects.str();
    info->publish(text);
    mask_pub->publish(*cv_bridge::CvImage(msg->header, "mono8", mask).toImageMsg());
    result->publish(*frame->toImageMsg());
    RCLCPP_INFO_THROTTLE(node->get_logger(), *node->get_clock(), 1000, "%s", text.data.c_str());
  });
  rclcpp::spin(node);
  rclcpp::shutdown();
}
