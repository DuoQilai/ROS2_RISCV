#include <cmath>
#include <moveit_cartesian_cpp/paths.hpp>

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "curve_paths", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    const auto start = cartesian::pose(0.4, 0, 0.35);
    cartesian::move(arm, start, "S 形起点");
    std::vector<geometry_msgs::msg::Pose> points;
    for (int i = 0; i < 20; ++i) {
      const double t = i / 20.0;
      points.push_back(cartesian::pose(start.position.x + t * 0.1,
        start.position.y + 0.05 * std::sin(t * 4 * std::acos(-1.0)), start.position.z));
    }
    cartesian::follow(arm, points);
    cartesian::move(arm, start, "锯齿形起点");
    points.clear();
    for (int i = 0; i < 4; ++i) {
      const int direction = i % 2 == 0 ? 1 : -1;
      for (int j = 0; j < 10; ++j) {
        const double t = j / 10.0;
        points.push_back(cartesian::pose(start.position.x + i * 0.02 + t * 0.02,
          start.position.y + direction * 0.08 * t, start.position.z));
      }
    }
    cartesian::follow(arm, points);
    cartesian::home(arm);
  });
}
