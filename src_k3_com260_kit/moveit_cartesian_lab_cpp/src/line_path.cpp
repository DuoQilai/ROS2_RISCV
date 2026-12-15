#include <moveit_cartesian_cpp/paths.hpp>

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "line_path", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    cartesian::move(arm, cartesian::pose(0.3, 0, 0.45), "直线起点");
    auto point = arm.getCurrentPose().pose;
    std::vector<geometry_msgs::msg::Pose> points;
    point.position.z += 0.1; points.push_back(point);
    point.position.y += 0.15; points.push_back(point);
    point.position.z -= 0.1; points.push_back(point);
    point.position.y -= 0.15; points.push_back(point);
    cartesian::follow(arm, points, 0.01, 100);
  });
}
