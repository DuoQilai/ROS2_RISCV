#include "camera.hpp"
#include <opencv2/aruco.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <sensor_msgs/srv/set_camera_info.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>

using namespace std::chrono_literals;
using SetInfo = sensor_msgs::srv::SetCameraInfo;
const cv::Matx33d K(530, 0, 320, 0, 530, 240, 0, 0, 1);

cv::Mat marker(int id, bool april = false)
{
  cv::Mat img;
  auto dict = cv::aruco::getPredefinedDictionary(
    april ? cv::aruco::DICT_APRILTAG_36h11 : cv::aruco::DICT_6X6_250);
  dict.generateImageMarker(id, 200, img);
  cv::cvtColor(img, img, cv::COLOR_GRAY2BGR);
  return img;
}

void project(cv::Mat &frame, const cv::Mat &pattern, const std::vector<cv::Point2f> &quad)
{
  float w = pattern.cols, h = pattern.rows;
  std::vector<cv::Point2f> corners{{0,0}, {w,0}, {w,h}, {0,h}};
  cv::warpPerspective(pattern, frame, cv::getPerspectiveTransform(corners, quad),
                      frame.size(), cv::INTER_LINEAR, cv::BORDER_TRANSPARENT);
}

void checkerboard(cv::Mat &frame, int n)
{
  cv::Mat board(700, 900, CV_8UC3, cv::Scalar::all(255));
  for (int y = 0; y < 7; ++y)
    for (int x = 0; x < 9; ++x)
      if ((x+y)%2 == 0) cv::rectangle(board, {100*x,100*y,100,100}, {}, cv::FILLED);
  const double t = n * 0.41;
  const double z = 0.54 + 0.19 * sin(t);
  cv::Vec3d r(0.48*sin(1.4*t), 0.58*cos(0.9*t), 0.16*sin(t));
  cv::Vec3d p((0.46*z-0.13)*sin(2.1*t), (0.36*z-0.1)*cos(1.7*t), z);
  // Include the edges and a close-up before mixing oblique views.
  const cv::Vec3d extremes[]{{-0.275,0,0.70},{0.275,0,0.70},{0,-0.196,0.70},
                             {0,0.196,0.70},{0,0,0.30}};
  if (n%24 < 5) {
    p = extremes[n%24];
    r = cv::Vec3d(0,0,0);
  }
  std::vector<cv::Point3f> pts;
  for (auto v : std::vector<cv::Point2f>{{-4.5,-3.5},{4.5,-3.5},{4.5,3.5},{-4.5,3.5}})
    pts.emplace_back(v.x*0.0245, v.y*0.0245, 0);
  std::vector<cv::Point2f> quad;
  cv::projectPoints(pts, r, p, K, cv::noArray(), quad);
  project(frame, board, quad);
  static const cv::Mat pixels = [] {
    cv::Mat grid(480*640, 1, CV_32FC2), map;
    for (int i=0; i<grid.rows; ++i) grid.at<cv::Vec2f>(i) = cv::Vec2f(i%640, i/640);
    cv::undistortPoints(grid, map, K, cv::Vec4d(-0.12,0.035,0,0), cv::noArray(), K);
    return map.reshape(2, 480);
  }();
  cv::Mat distorted;
  cv::remap(frame, distorted, pixels, {}, cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar::all(245));
  frame = distorted;
}

// A rigid 94 mm target on the wrist, viewed by a fixed downward-looking camera.
void wrist(cv::Mat &frame, tf2_ros::Buffer &tf)
{
  tf2::Transform tool;
  tf2::fromMsg(tf.lookupTransform("base_link", "gripper_centor_link", tf2::TimePointZero).transform, tool);
  static const auto mounting = tool.getRotation().inverse();
  tf2::Transform target(tool.getRotation() * mounting, tool.getOrigin());
  const tf2::Transform camera(tf2::Quaternion(1,0,0,0), {0.42,-0.05,1.32});
  auto optical = camera.inverse() * target;
  std::vector<cv::Point2f> quad;
  for (auto v : std::vector<cv::Point2f>{{-1,1},{1,1},{1,-1},{-1,-1}}) {
    auto p = optical * tf2::Vector3(0.047*v.x, 0.047*v.y, 0);
    quad.emplace_back(320 + 530*p.x()/p.z(), 240 + 530*p.y()/p.z());
  }
  project(frame, marker(1), quad);
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("sim_camera");
  auto mode = node->declare_parameter<std::string>("scene", "shapes");
  cv::Mat sample;
  if (mode == "objects") {
    sample = cv::imread(node->declare_parameter<std::string>("photo", "bus.jpg"));
    if (sample.empty()) return 1;
    cv::resize(sample, sample, {330,440});
  } else if (mode == "grid") {
    sample = cv::imread("aruco_board.png");
    if (sample.empty()) return 1;
    cv::resize(sample, sample, {420, 280}, 0, 0, cv::INTER_NEAREST);
  } else if (mode != "shapes" && mode != "board" && mode != "tags" &&
             mode != "april" && mode != "wrist" && mode != "blank") {
    RCLCPP_ERROR(node->get_logger(), "Unknown scene: %s", mode.c_str());
    return 1;
  }
  tf2_ros::Buffer tf(node->get_clock());
  tf2_ros::TransformListener listener(tf);
  auto images = node->create_publisher<Image>("/image_raw", 10);
  auto params = node->create_publisher<CameraInfo>("/camera_info", 10);
  auto info = intrinsics();
  auto set = node->create_service<SetInfo>("/camera/set_camera_info",
    [&](SetInfo::Request::SharedPtr req, SetInfo::Response::SharedPtr res) {
      auto &v = req->camera_info;
      res->success = v.width == 640 && v.height == 480 && v.k[0] > 0 && v.k[4] > 0;
      if (res->success) info = v;
      RCLCPP_INFO(node->get_logger(), "CameraInfo fx=%.3f fy=%.3f", info.k[0], info.k[4]);
    });
  int n = 0;
  auto timer = node->create_wall_timer(33ms, [&] {
    cv::Mat frame(480,640,CV_8UC3,cv::Scalar::all(245));
    int dx = cvRound(42*sin(n++ * 0.04));
    if (mode == "board") checkerboard(frame, n/14);
    if (mode == "shapes") {
      cv::circle(frame, {140+dx,125}, 55, {0,0,255}, cv::FILLED);
      cv::rectangle(frame, {340-dx,65,160,95}, {0,255,0}, cv::FILLED);
      cv::rectangle(frame, {90-dx,260,120,120}, {255,0,0}, cv::FILLED);
      std::vector<cv::Point> tri{{430+dx,240},{350+dx,388},{510+dx,388}};
      cv::fillConvexPoly(frame, tri, {0,255,255});
    }
    if (mode == "objects") {
      cv::rectangle(frame, {145+dx,10,350,460}, {0,255,0}, 8);
      sample.copyTo(frame(cv::Rect(155+dx,20,330,440)));
    }
    if (mode == "grid") sample.copyTo(frame(cv::Rect(110+dx,100,420,280)));
    if (mode == "april" || mode == "tags") {
      for (int i = 0; i < 4; ++i) {
        int size = i < 2 ? 130 : 80;
        cv::resize(marker(i+1, mode == "april"),
          frame(cv::Rect(95+295*(i%2)+dx,45+230*(i/2),size,size)), {size,size});
      }
    }
    if (mode == "wrist") {
      try { wrist(frame, tf); }
      catch (const tf2::TransformException &e) {
        RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 3000, "%s", e.what());
        return;
      }
    }
    info.header.stamp = node->now();
    info.header.frame_id = "camera_link";
    params->publish(info);
    images->publish(*cv_bridge::CvImage(info.header, "bgr8", frame).toImageMsg());
  });
  rclcpp::spin(node);
  rclcpp::shutdown();
}
