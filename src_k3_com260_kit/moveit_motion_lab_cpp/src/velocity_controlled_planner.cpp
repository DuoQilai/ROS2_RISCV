#include <moveit_fk_ik_lab_cpp/runner.hpp>

int main(int argc, char** argv)
{
  return moveit_lab::run(argc, argv, "velocity_controlled_planner", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    const std::vector<double> target{0.5, -0.5, 0.3, -0.1, 0.0, 0.0};
    for (const double factor : {0.2, 0.5, 1.0}) {
      arm.setStartStateToCurrentState();
      arm.setMaxVelocityScalingFactor(factor);
      arm.setMaxAccelerationScalingFactor(factor);
      moveit_lab::require(arm.setJointValueTarget(target), "Joint target is outside limits");
      moveit_lab::MoveGroup::Plan plan;
      moveit_lab::require(arm.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS,
                          "Velocity comparison planning failed");
      const auto& points = plan.trajectory_.joint_trajectory.points;
      moveit_lab::require(!points.empty(), "Planned trajectory has no points");
      const auto& end = points.back().time_from_start;
      RCLCPP_INFO(node->get_logger(), "速度: %.1f, 加速度: %.1f, 轨迹时长: %.6fs",
                  factor, factor, end.sec + end.nanosec * 1e-9);
      moveit_lab::require(moveit_lab::execute_plan(arm, plan) == moveit::core::MoveItErrorCode::SUCCESS,
                          "Velocity comparison execution failed");
      if (factor < 1.0) {
        rclcpp::sleep_for(std::chrono::seconds(1));
        arm.setMaxVelocityScalingFactor(0.5);
        arm.setMaxAccelerationScalingFactor(0.5);
        moveit_lab::require(arm.setJointValueTarget(std::vector<double>(6, 0.0)),
                            "Home joint target is outside limits");
        moveit_lab::execute(arm, "Home");
      }
    }
    RCLCPP_INFO(node->get_logger(), "速度演示完成");
  });
}
