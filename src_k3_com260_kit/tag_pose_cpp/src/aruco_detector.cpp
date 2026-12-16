#include <cv_bridge/cv_bridge.h>
#include <opencv2/aruco.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/transform_broadcaster.h>

using Pose = geometry_msgs::msg::PoseStamped;
using Info = sensor_msgs::msg::CameraInfo;
using Image = sensor_msgs::msg::Image;

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("aruco_detector");
  const auto size = node->declare_parameter("marker_size", 0.065);
  const bool multi = node->declare_parameter("multi_size", false);
  auto dict = node->declare_parameter<std::string>("dictionary", "DICT_6X6_250");
  bool april = dict == "DICT_APRILTAG_36h11";
  if ((!april && dict != "DICT_6X6_250") || size <= 0) {
    RCLCPP_ERROR(node->get_logger(), "Invalid dictionary or marker size");
    return 1;
  }
  cv::aruco::DetectorParameters options;
  options.cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;
  cv::aruco::ArucoDetector detector(cv::aruco::getPredefinedDictionary(
    april ? cv::aruco::DICT_APRILTAG_36h11 : cv::aruco::DICT_6X6_250), options);
  tf2_ros::TransformBroadcaster tf(node);
  auto pose = node->create_publisher<Pose>("/aruco/pose", 10);
  std::map<int, rclcpp::Publisher<Pose>::SharedPtr> poses;
  for (int id=1; id<=4; ++id)
    poses[id] = node->create_publisher<Pose>("/aruco/id_"+std::to_string(id)+"/pose", 10);
  auto pub = node->create_publisher<Image>("/aruco/result", 10);
  Info::ConstSharedPtr info;
  auto params = node->create_subscription<Info>("/camera_info", 10, [&](Info::ConstSharedPtr m) {
    info = m;
  });
  auto sub = node->create_subscription<Image>("/image_raw", 1, [&](Image::ConstSharedPtr msg) {
    if (!info || info->k[0] <= 0 || info->width != msg->width || info->height != msg->height) return;
    cv::Mat k = cv::Mat(info->k, true).reshape(1, 3);
    auto frame = cv_bridge::toCvCopy(msg, "bgr8");
    std::vector<std::vector<cv::Point2f>> corners;
    std::vector<int> ids;
    detector.detectMarkers(frame->image, corners, ids);
    cv::aruco::drawDetectedMarkers(frame->image, corners, ids);
    std::ostringstream summary;
    for (size_t i=0; i<ids.size(); ++i) {
      int id = ids[i];
      float h = (multi && (id==3 || id==4) ? 0.040 : size) / 2;
      std::vector<cv::Point3f> square{{-h,h,0},{h,h,0},{h,-h,0},{-h,-h,0}};
      cv::Vec3d r, t;
      if (!cv::solvePnP(square, corners[i], k, info->d, r, t) || t[2] <= 0) continue;
      cv::drawFrameAxes(frame->image, k, info->d, r, t, 0.03);
      cv::Matx33d a;
      cv::Rodrigues(r, a);
      tf2::Quaternion q;
      tf2::Matrix3x3(a(0,0),a(0,1),a(0,2),a(1,0),a(1,1),a(1,2),a(2,0),a(2,1),a(2,2)).getRotation(q);
      geometry_msgs::msg::TransformStamped transform;
      transform.header = msg->header;
      transform.child_frame_id = (april ? "april_" : "aruco_") + std::to_string(id);
      transform.transform = tf2::toMsg(tf2::Transform(q, {t[0],t[1],t[2]}));
      tf.sendTransform(transform);
      Pose m;
      m.header = msg->header;
      m.pose.position.x = t[0];
      m.pose.position.y = t[1];
      m.pose.position.z = t[2];
      m.pose.orientation = transform.transform.rotation;
      pose->publish(m);
      if (poses.count(id)) poses.at(id)->publish(m);
      summary << " " << id << "=" << t;
    }
    pub->publish(*frame->toImageMsg());
    RCLCPP_INFO_THROTTLE(node->get_logger(), *node->get_clock(), 1000,
                         "Markers: %zu%s", ids.size(), summary.str().c_str());
  });
  rclcpp::spin(node);
  rclcpp::shutdown();
}
