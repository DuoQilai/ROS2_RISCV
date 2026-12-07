#include <moveit_fk_ik_lab_cpp/runner.hpp>

int main(int argc, char** argv)
{
  return moveit_lab::run(argc, argv, "basic_planner", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    arm.setStartStateToCurrentState();
    moveit_lab::require(arm.setJointValueTarget(std::vector<double>{0.5, -0.3, 0.0, 0.0, 0.0, 0.0}),
                        "Joint target is outside limits");
    moveit_lab::MoveGroup::Plan plan;
    moveit_lab::require(static_cast<bool>(arm.plan(plan)), "Planning failed");
    moveit_lab::require(static_cast<bool>(moveit_lab::execute_plan(arm, plan)), "Execution failed");
    RCLCPP_INFO(node->get_logger(), "轨迹执行完成");
  });
}
