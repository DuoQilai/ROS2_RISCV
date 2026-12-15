#include <vector>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <moveit_fk_ik_lab_cpp/runner.hpp>

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "cartesian_line_planner", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    moveit_lab::require(arm.setEndEffectorLink("gripper_centor_link"), "Missing end effector");
    arm.setGoalPositionTolerance(0.005);
    arm.setGoalOrientationTolerance(0.005);
    moveit_lab::require(arm.setNamedTarget("Home"), "Missing Home target");
    moveit_lab::execute(arm, "Home");

    geometry_msgs::msg::Pose target;
    target.position.x = 0.4;
    target.position.z = 0.35;
    target.orientation.w = 1.0;
    moveit_lab::require(arm.setPoseTarget(target), "Invalid start pose");
    moveit_lab::execute(arm, "矩形起点");

    const auto start = arm.getCurrentPose().pose;
    auto waypoint = start;
    std::vector<geometry_msgs::msg::Pose> waypoints{start};
    waypoint.position.z -= 0.1;
    waypoints.push_back(waypoint);
    waypoint.position.y += 0.1;
    waypoints.push_back(waypoint);
    waypoint.position.z += 0.1;
    waypoints.push_back(waypoint);
    waypoints.push_back(start);

    arm.setStartStateToCurrentState();
    moveit_msgs::msg::RobotTrajectory trajectory;
    double fraction = 0.0;
    for (int attempt = 1; fraction < 1.0 && attempt <= 100; ++attempt) {
      moveit_lab::require(moveit_lab::running(), "Planning interrupted");
      fraction = arm.computeCartesianPath(waypoints, 0.01, 0.0, trajectory, true);
      if (attempt % 10 == 0)
        RCLCPP_INFO(node->get_logger(), "尝试 %d/100, 覆盖率: %.1f%%", attempt, fraction * 100);
    }
    moveit_lab::require(fraction >= 1.0, "Cartesian planning incomplete: " + std::to_string(fraction));
    moveit_lab::require(static_cast<bool>(moveit_lab::execute_plan(arm, trajectory)), "Cartesian execution failed");
    RCLCPP_INFO(node->get_logger(), "笛卡尔路径规划成功，覆盖率: %.6f", fraction);
    moveit_lab::require(arm.setNamedTarget("Home"), "Missing Home target");
    moveit_lab::execute(arm, "Home");
  });
}
