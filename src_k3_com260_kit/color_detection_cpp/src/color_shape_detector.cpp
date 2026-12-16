#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>

using Image = sensor_msgs::msg::Image;

std::string shape(const std::vector<cv::Point> &c)
{
  std::vector<cv::Point> vertices;
  cv::approxPolyDP(c, vertices, 0.04 * cv::arcLength(c, true), true);
  if (vertices.size() == 3) return "triangle";
  if (vertices.size() == 4) {
    auto box = cv::boundingRect(c);
    double aspect = double(box.width)/box.height;
    return 0.9 < aspect && aspect < 1.1 ? "square" : "rectangle";
  }
  return vertices.size() > 6 ? "circle" : "polygon";
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("color_shape_detector");
  bool multi = node->declare_parameter("multi_color", false);
  struct Range { std::string name; int low, high; cv::Scalar color; };
  std::vector<Range> ranges{{"red",0,10,{0,0,255}}, {"blue",100,multi?124:130,{255,0,0}},
    {"green",35,multi?77:85,{0,160,0}}, {"yellow",multi?26:20,multi?34:35,{0,165,190}}};
  if (multi) ranges.push_back({"orange",11,25,{0,110,255}});
  auto pub = node->create_publisher<Image>("/detection/color_shape", 10);
  auto sub = node->create_subscription<Image>("/image_raw", 10, [&](Image::ConstSharedPtr msg) {
    auto frame = cv_bridge::toCvCopy(msg, "bgr8");
    cv::Mat hsv, mask;
    cv::cvtColor(frame->image, hsv, cv::COLOR_BGR2HSV);
    std::string found;
    const int s = multi ? 43 : 50, v = multi ? 46 : 50;
    for (const auto &r : ranges) {
      cv::inRange(hsv, cv::Scalar(r.low,s,v), cv::Scalar(r.high,255,255), mask);
      if (r.name == "red") {
        cv::Mat red;
        cv::inRange(hsv, cv::Scalar(multi?156:170,s,v), cv::Scalar(180,255,255), red);
        mask |= red;
      }
      auto kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, {3,3});
      cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);
      cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);
      std::vector<std::vector<cv::Point>> contours;
      cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
      for (const auto &c : contours) {
        if (cv::contourArea(c) < 1000) continue;
        auto box = cv::boundingRect(c);
        auto label = r.name + " " + shape(c);
        found += label + " ";
        cv::rectangle(frame->image, box, r.color, 2);
        cv::putText(frame->image, label, box.tl()-cv::Point(0,8), 0, 0.65, r.color, 2);
      }
    }
    pub->publish(*frame->toImageMsg());
    RCLCPP_INFO_THROTTLE(node->get_logger(), *node->get_clock(), 1000, "%s", found.c_str());
  });
  rclcpp::spin(node);
  rclcpp::shutdown();
}
