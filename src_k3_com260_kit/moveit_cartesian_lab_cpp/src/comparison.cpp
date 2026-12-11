#include <moveit_cartesian_cpp/paths.hpp>

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "comparison", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    // COM260: translate all comparison waypoints by +0.05 m along X.
    cartesian::move(arm, cartesian::pose(0.35, 0, 0.4), "对比起点");
    auto point = arm.getCurrentPose().pose;
    std::vector<geometry_msgs::msg::Pose> points;
    point.position.x += 0.1; point.position.y += 0.1; point.position.z -= 0.05;
    points.push_back(point);
    point.position.x -= 0.2; point.position.y -= 0.1; point.position.z += 0.1;
    points.push_back(point);
    point.position.x += 0.1; points.push_back(point);
    for (const auto& target : points) cartesian::move(arm, target, "非笛卡尔逐点运动");
    std::cout << "笛卡尔模式" << std::endl;
    cartesian::follow(arm, points);
  });
}
