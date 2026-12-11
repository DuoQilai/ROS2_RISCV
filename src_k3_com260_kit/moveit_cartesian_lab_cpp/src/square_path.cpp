#include <moveit_cartesian_cpp/paths.hpp>

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "square_path", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    constexpr double side = 0.12;
    // COM260: translate the original square by +0.05 m along X.
    cartesian::move(arm, cartesian::pose(0.35, -side / 2, 0.35), "方形起点");
    auto point = arm.getCurrentPose().pose;
    std::vector<geometry_msgs::msg::Pose> points;
    const std::vector<std::vector<double>> corners = {
      {0, side}, {side, 0}, {0, -side}, {-side, 0}};
    for (const auto& offset : corners) {
      point.position.x += offset[0]; point.position.y += offset[1];
      for (int i = 0; i < 11; ++i) points.push_back(point);
    }
    cartesian::follow(arm, points, 0.005);
    cartesian::home(arm);
  });
}
