#include <moveit_fk_ik_lab_cpp/runner.hpp>

int main(int argc, char** argv)
{
  return moveit_lab::run(argc, argv, "state_monitor", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    auto next = node->now() + rclcpp::Duration(2, 0);
    rclcpp::WallRate poll(20);
    while (moveit_lab::running()) {
      if (node->now() < next) {
        poll.sleep();
        continue;
      }
      next += rclcpp::Duration(2, 0);
      const auto state = arm.getCurrentState(1.0);
      moveit_lab::require(state != nullptr, "No current joint state received");
      for (int i = 1; i <= 6; ++i) {
        const std::string name = "arm_" + std::to_string(i) + "_joint";
        RCLCPP_INFO(node->get_logger(), "%s: %.4f", name.c_str(), state->getVariablePosition(name));
      }
    }
  });
}
