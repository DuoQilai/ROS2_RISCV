#include <cmath>
#include <vector>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <moveit_fk_ik_lab_cpp/runner.hpp>

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "cartesian_arc_planner", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    moveit_lab::require(arm.setEndEffectorLink("gripper_centor_link"), "Missing end effector");
    arm.setGoalPositionTolerance(0.001);
    arm.setGoalOrientationTolerance(0.001);
    arm.setMaxVelocityScalingFactor(0.5);
    arm.setMaxAccelerationScalingFactor(0.5);
    moveit_lab::require(arm.setNamedTarget("Home"), "Missing Home target");
    moveit_lab::execute(arm, "Home");

    geometry_msgs::msg::Pose target;
    target.position.x = 0.4;
    target.position.z = 0.35;
    target.orientation.w = 1.0;
    moveit_lab::require(arm.setPoseTarget(target), "Invalid arc center");
    moveit_lab::execute(arm, "圆弧中心");

    std::vector<geometry_msgs::msg::Pose> waypoints;
    for (double angle = 0; angle < 2 * std::acos(-1.0); angle += 0.015) {
      auto waypoint = target;
      waypoint.position.y = 0.1 * std::cos(angle);
      waypoint.position.z = target.position.z + 0.1 * std::sin(angle);
      waypoints.push_back(waypoint);
    }
    arm.setStartStateToCurrentState();
    moveit_msgs::msg::RobotTrajectory trajectory;
    double fraction = 0.0;
    for (int attempt = 0; fraction < 1.0 && attempt < 100; ++attempt) {
      moveit_lab::require(moveit_lab::running(), "Planning interrupted");
      fraction = arm.computeCartesianPath(waypoints, 0.01, 0.0, trajectory, true);
    }
    moveit_lab::require(fraction >= 1.0, "Cartesian planning incomplete: " + std::to_string(fraction));
    // Humble's Cartesian service does not apply the MoveGroup scaling setting.
    for (auto& point : trajectory.joint_trajectory.points) {
      const double seconds = rclcpp::Duration(point.time_from_start).seconds();
      point.time_from_start = rclcpp::Duration::from_seconds(seconds / 0.5);
      for (auto& velocity : point.velocities) velocity *= 0.5;
      for (auto& acceleration : point.accelerations) acceleration *= 0.25;
    }
    moveit_lab::require(static_cast<bool>(moveit_lab::execute_plan(arm, trajectory)), "Cartesian execution failed");
    RCLCPP_INFO(node->get_logger(), "圆弧路径规划成功，覆盖率: %.6f", fraction);
    moveit_lab::require(arm.setNamedTarget("Home"), "Missing Home target");
    moveit_lab::execute(arm, "Home");
  });
}
