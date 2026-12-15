#include <moveit_cartesian_cpp/paths.hpp>

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "beeline_demo", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    const bool use_cartesian = node->has_parameter("cartesian") ?
      node->get_parameter("cartesian").as_bool() : node->declare_parameter("cartesian", true);
    cartesian::home(arm);
    cartesian::move(arm, cartesian::pose(0.4, 0, 0.45), "三角形起点");
    const auto start = arm.getCurrentPose().pose;
    auto point = start;
    std::vector<geometry_msgs::msg::Pose> points{start};
    point.position.z -= 0.2; point.position.y -= 0.1; points.push_back(point);
    point.position.y += 0.2; points.push_back(point); points.push_back(start);
    if (use_cartesian) cartesian::follow(arm, points, 0.01, 100);
    else for (const auto& target : points) cartesian::move(arm, target, "逐点运动");
    cartesian::home(arm);
  });
}
