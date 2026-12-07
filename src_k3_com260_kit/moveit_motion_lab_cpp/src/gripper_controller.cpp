#include <moveit_fk_ik_lab_cpp/runner.hpp>

int main(int argc, char** argv)
{
  return moveit_lab::run(argc, argv, "gripper_controller", [](const auto& node) {
    auto gripper = moveit_lab::make_group(node, "gripper");
    for (const double position : {0.65, 0.0, 0.3, 0.65}) {
      moveit_lab::require(gripper.setJointValueTarget(std::vector<double>{position, position}),
                          "Gripper target is outside limits");
      moveit_lab::execute(gripper, "gripper position " + std::to_string(position));
      RCLCPP_INFO(node->get_logger(), "手爪位置: [%.2f, %.2f]", position, position);
    }
    RCLCPP_INFO(node->get_logger(), "手爪控制演示完成");
  });
}
