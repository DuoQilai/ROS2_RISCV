#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <map>

using Detections = vision_msgs::msg::Detection2DArray;
using Pose = geometry_msgs::msg::PoseStamped;

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("detection_to_pose");
  auto pub = node->create_publisher<Pose>("/target_pose", 10);
  struct Track { vision_msgs::msg::BoundingBox2D box; int lost; };
  std::map<std::string, Track> tracks;
  auto sub = node->create_subscription<Detections>("/yolo/detections", 10,
    [&](Detections::ConstSharedPtr msg) {
      for (auto &[id, track] : tracks) ++track.lost;
      for (const auto &d : msg->detections) {
        if (d.results.empty()) continue;
        const auto &id = d.results.front().hypothesis.class_id;
        tracks[id] = {d.bbox, 0};
        auto center = d.bbox.center.position;
        Pose pose;
        pose.header = msg->header;
        auto &p = pose.pose.position;
        p.z = 0.5;
        p.x = (center.x - 320) * p.z / 600;
        p.y = (center.y - 240) * p.z / 600;
        pose.pose.orientation.w = 1;
        pub->publish(pose);
        RCLCPP_INFO(node->get_logger(), "%s (%.3f,%.3f,%.3f)", id.c_str(), p.x, p.y, p.z);
      }
      for (auto it = tracks.begin(); it != tracks.end(); )
        if (it->second.lost > 10) it = tracks.erase(it);
        else ++it;
      RCLCPP_INFO(node->get_logger(), "tracked classes=%zu", tracks.size());
    });
  rclcpp::spin(node);
  rclcpp::shutdown();
}
