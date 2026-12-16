#include "camera.hpp"
#include <image_transport/image_transport.hpp>

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("image_transport_demo");
  image_transport::ImageTransport transport(node);
  auto pub = transport.advertise("/camera/image", 10);
  auto out = node->create_publisher<Image>("/image_received", 10);
  auto sub = node->create_subscription<Image>("/image_raw", 10,
    [&](Image::ConstSharedPtr msg) { pub.publish(msg); });
  auto received = image_transport::create_subscription(node.get(), "/camera/image",
    [&](const Image::ConstSharedPtr &msg) {
      out->publish(*msg);
      RCLCPP_INFO_THROTTLE(node->get_logger(), *node->get_clock(), 1000,
        "Decoded %ux%u %s", msg->width, msg->height, msg->encoding.c_str());
    }, node->declare_parameter<std::string>("transport", "compressed"));
  rclcpp::spin(node);
  rclcpp::shutdown();
}
