#pragma once
#include <vector>
#include <moveit_fk_ik_lab_cpp/runner.hpp>

namespace cartesian {
inline geometry_msgs::msg::Pose pose(double x, double y, double z) {
  geometry_msgs::msg::Pose result;
  result.position.x = x; result.position.y = y; result.position.z = z;
  result.orientation.w = 1.0;
  return result;
}
inline void move(moveit_lab::MoveGroup& arm, const geometry_msgs::msg::Pose& target,
                 const std::string& description) {
  moveit_lab::require(arm.setPoseTarget(target), "Invalid target: " + description);
  moveit_lab::execute(arm, description);
  const auto actual = arm.getCurrentPose().pose.position;
  std::cout << "末端反馈: " << actual.x << ", " << actual.y << ", " << actual.z << std::endl;
}
inline void home(moveit_lab::MoveGroup& arm) {
  moveit_lab::require(arm.setNamedTarget("Home"), "Missing Home target");
  moveit_lab::execute(arm, "Home");
}
inline void follow(moveit_lab::MoveGroup& arm,
                   const std::vector<geometry_msgs::msg::Pose>& points,
                   double step = 0.01, int attempts = 1) {
  arm.setStartStateToCurrentState();
  moveit_msgs::msg::RobotTrajectory trajectory;
  double fraction = 0;
  for (int i = 0; i < attempts && fraction < 1.0; ++i) {
    moveit_lab::require(moveit_lab::running(), "Planning interrupted");
    fraction = arm.computeCartesianPath(points, step, 0.0, trajectory, true);
    std::cout << "笛卡尔覆盖率: " << fraction << std::endl;
  }
  moveit_lab::require(fraction >= 1.0, "Cartesian path incomplete");
  moveit_lab::require(static_cast<bool>(moveit_lab::execute_plan(arm, trajectory)),
                      "Cartesian execution failed");
}
}  // namespace cartesian
