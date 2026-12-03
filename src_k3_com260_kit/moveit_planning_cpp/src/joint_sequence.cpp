#include <moveit_fk_ik_lab_cpp/runner.hpp>

int main(int argc, char** argv)
{
  return moveit_lab::run(argc, argv, "joint_sequence", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    auto gripper = moveit_lab::make_group(node, "gripper");
    const auto execute = [&](auto& group, const char* label, int pause_ms) {
      group.setStartStateToCurrentState();
      moveit_lab::MoveGroup::Plan plan;
      moveit_lab::require(static_cast<bool>(group.plan(plan)), std::string("Planning failed: ") + label);
      moveit_lab::require(static_cast<bool>(moveit_lab::execute_plan(group, plan)), std::string("Execution failed: ") + label);
      RCLCPP_INFO(node->get_logger(), "%s", label);
      moveit_lab::require(rclcpp::sleep_for(std::chrono::milliseconds(pause_ms)), "Interrupted");
    };
    moveit_lab::require(arm.setNamedTarget("Home"), "Home target is missing");
    execute(arm, "Home", 1000);
    moveit_lab::require(gripper.setJointValueTarget(std::vector<double>{0.65, 0.65}), "Invalid gripper target");
    execute(gripper, "打开夹爪", 500);
    for (const auto& joints : std::vector<std::vector<double>>{
           {0.5, -0.3, 0.2, 0.0, 0.0, 0.0}, {-0.5, -0.5, 0.8, 0.0, 0.0, 0.0}}) {
      moveit_lab::require(arm.setJointValueTarget(joints), "Joint target is outside limits");
      execute(arm, "执行关节目标", 1000);
    }
    moveit_lab::require(gripper.setJointValueTarget(std::vector<double>{0.0, 0.0}), "Invalid gripper target");
    execute(gripper, "关闭夹爪", 500);
    moveit_lab::require(arm.setNamedTarget("Home"), "Home target is missing");
    execute(arm, "Home", 0);
    RCLCPP_INFO(node->get_logger(), "关节空间规划演示完成");
  });
}
