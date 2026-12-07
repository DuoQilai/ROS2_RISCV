#include <algorithm>
#include <moveit_fk_ik_lab_cpp/runner.hpp>

int main(int argc, char** argv)
{
  return moveit_lab::run(argc, argv, "multi_target_planner", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    arm.setGoalPositionTolerance(0.01);
    arm.setGoalOrientationTolerance(0.01);
    const auto execute = [&](const char* label) {
      arm.setStartStateToCurrentState();
      moveit_lab::MoveGroup::Plan plan;
      moveit_lab::require(static_cast<bool>(arm.plan(plan)), std::string("Planning failed: ") + label);
      const auto& trajectory = plan.trajectory_.joint_trajectory;
      moveit_lab::require(!trajectory.points.empty(), "Planned trajectory has no points");
      const auto& end = trajectory.points.back().time_from_start;
      RCLCPP_INFO(node->get_logger(), "%s: 轨迹点=%zu, 总时长=%.6fs, 规划耗时=%.6fs",
                  label, trajectory.points.size(), end.sec + end.nanosec * 1e-9, plan.planning_time_);
      for (std::size_t j = 0; j < trajectory.joint_names.size(); ++j) {
        double low = trajectory.points.front().positions[j], high = low;
        for (const auto& point : trajectory.points) {
          low = std::min(low, point.positions[j]);
          high = std::max(high, point.positions[j]);
        }
        RCLCPP_INFO(node->get_logger(), "%s 范围: %.6f rad", trajectory.joint_names[j].c_str(), high - low);
      }
      moveit_lab::require(static_cast<bool>(moveit_lab::execute_plan(arm, plan)), std::string("Execution failed: ") + label);
      moveit_lab::require(rclcpp::sleep_for(std::chrono::milliseconds(500)), "Interrupted");
    };
    moveit_lab::require(arm.setNamedTarget("Home"), "Home target is missing");
    execute("Home");
    moveit_lab::require(arm.setJointValueTarget(std::vector<double>{0.5, -0.5, 0.3, 0.0, 0.0, 0.0}),
                        "Joint target is outside limits");
    execute("关节运动1");
    moveit_lab::require(arm.setNamedTarget("Home"), "Home target is missing");
    execute("Home");
    geometry_msgs::msg::Pose pose;
    pose.position.x = 0.4;
    pose.position.z = 0.3;
    pose.orientation.w = 1.0;
    moveit_lab::require(arm.setPoseTarget(pose, "gripper_centor_link"), "Invalid pose target");
    execute("笛卡尔运动1");
    RCLCPP_INFO(node->get_logger(), "演示完成");
  });
}
