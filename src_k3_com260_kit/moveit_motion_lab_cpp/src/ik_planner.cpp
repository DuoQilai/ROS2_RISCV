#include <array>
#include <cmath>
#include <moveit_fk_ik_lab_cpp/runner.hpp>

int main(int argc, char** argv)
{
  return moveit_lab::run(argc, argv, "ik_planner", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    arm.setPoseReferenceFrame("base_link");
    arm.setGoalPositionTolerance(0.01);
    arm.setGoalOrientationTolerance(0.02);
    arm.setMaxVelocityScalingFactor(0.5);
    arm.setMaxAccelerationScalingFactor(0.5);
    moveit_lab::require(arm.setNamedTarget("Home"), "Home target is missing");
    moveit_lab::execute(arm, "Home");
    const std::array<std::array<double, 3>, 4> targets{{
      {0.3, 0.0, 0.3}, {0.2, 0.15, 0.3},
      {0.2, -0.15, 0.3}, {0.2, 0.0, 0.35}}};
    bool complete = true;
    for (const auto& target : targets) {
      moveit_lab::require(moveit_lab::running(), "Interrupted");
      geometry_msgs::msg::Pose pose;
      pose.position.x = target[0];
      pose.position.y = target[1];
      pose.position.z = target[2];
      pose.orientation.y = std::sqrt(0.5);  // RPY = (0, pi/2, 0).
      pose.orientation.w = std::sqrt(0.5);
      moveit_lab::require(arm.setPoseTarget(pose, "gripper_centor_link"), "Invalid pose target");
      arm.setStartStateToCurrentState();
      moveit_lab::MoveGroup::Plan plan;
      const bool planned = static_cast<bool>(arm.plan(plan));
      moveit_lab::require(moveit_lab::running(), "Planning interrupted");
      const bool executed = planned && static_cast<bool>(moveit_lab::execute_plan(arm, plan));
      complete = complete && executed;
      RCLCPP_INFO(node->get_logger(), "目标 (%.3f, %.3f, %.3f): planned=%d executed=%d",
                  target[0], target[1], target[2], planned, executed);
      for (int i = 0; i < 10; ++i) {
        moveit_lab::require(moveit_lab::running(), "Interrupted");
        rclcpp::sleep_for(std::chrono::milliseconds(100));
      }
    }
    arm.clearPoseTargets();
    moveit_lab::require(arm.setNamedTarget("Home"), "Home target is missing");
    moveit_lab::execute(arm, "Home");
    RCLCPP_INFO(node->get_logger(), "IK规划序列结束");
    moveit_lab::require(complete, "One or more IK targets failed");
  });
}
