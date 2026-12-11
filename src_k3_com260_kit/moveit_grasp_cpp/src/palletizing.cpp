#include <array>
#include <iostream>
#include <geometry_msgs/msg/pose.hpp>

int main() {
  const std::array<std::array<double, 3>, 6> positions{{
    {0.2, -0.1, 0.15}, {0.2, 0, 0.15}, {0.2, 0.1, 0.15},
    {0.25, -0.1, 0.25}, {0.25, 0, 0.25}, {0.25, 0.1, 0.25}}};
  for (const auto& xyz : positions) {
    geometry_msgs::msg::Pose pose;
    pose.position.x = xyz[0]; pose.position.y = xyz[1]; pose.position.z = xyz[2];
    pose.orientation.w = 1;
    std::cout << "放置位姿: " << pose.position.x << ',' << pose.position.y << ','
              << pose.position.z << " orientation.w=" << pose.orientation.w << '\n';
  }
  std::cout << "码垛已满\n";
}
