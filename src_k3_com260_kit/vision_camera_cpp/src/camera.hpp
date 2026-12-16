#pragma once
#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>

using Image = sensor_msgs::msg::Image;
using CameraInfo = sensor_msgs::msg::CameraInfo;

inline CameraInfo intrinsics()
{
  CameraInfo info;
  info.header.frame_id = "camera_link";
  info.width = 640;
  info.height = 480;
  info.distortion_model = "plumb_bob";
  info.d.assign(5, 0.);
  info.k = {530, 0, 320, 0, 530, 240, 0, 0, 1};
  info.r = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  info.p = {530, 0, 320, 0, 0, 530, 240, 0, 0, 0, 1, 0};
  return info;
}
