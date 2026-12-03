#include <array>
#include <moveit_fk_ik_lab_cpp/runner.hpp>

int main(int argc, char** argv)
{
  return moveit_lab::run(argc, argv, "pose_sequence", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    arm.setGoalPositionTolerance(0.02);
    arm.setGoalOrientationTolerance(0.03);
    arm.setMaxAccelerationScalingFactor(0.6);
    arm.setMaxVelocityScalingFactor(0.35);
    const std::array<std::array<double, 3>, 3> targets{{
      {0.35, 0.15, 0.25}, {0.35, -0.15, 0.25}, {0.4, -0.05, 0.4}}};
    bool complete = true;
    for (const auto& target : targets) {
      arm.clearPoseTargets();
      moveit_lab::require(arm.setNamedTarget("Home"), "Home target is missing");
      moveit_lab::execute(arm, "Home");
      geometry_msgs::msg::Pose pose;
      pose.position.x = target[0];
      pose.position.y = target[1];
      pose.position.z = target[2];
      pose.orientation.x = 1.0;  // RPY = (pi, 0, 0).
      pose.orientation.w = 0.0;
      moveit_lab::require(arm.setPoseTarget(pose, "gripper_centor_link"), "Invalid pose target");
      arm.setStartStateToCurrentState();
      moveit_lab::MoveGroup::Plan plan;
      const bool planned = static_cast<bool>(arm.plan(plan));
      const bool executed = planned && static_cast<bool>(moveit_lab::execute_plan(arm, plan));
      complete = complete && executed;
      RCLCPP_INFO(node->get_logger(), "目标 (%.2f, %.2f, %.2f): planned=%d executed=%d",
                  target[0], target[1], target[2], planned, executed);
      moveit_lab::require(rclcpp::sleep_for(std::chrono::seconds(1)), "Interrupted");
    }
    moveit_lab::require(complete, "One or more pose targets failed");
    RCLCPP_INFO(node->get_logger(), "IK规划演示完成");
  });
}
