#include <moveit_fk_ik_lab_cpp/runner.hpp>

int main(int argc, char** argv)
{
  return moveit_lab::run(argc, argv, "complete_sequence", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    auto gripper = moveit_lab::make_group(node, "gripper");
    const std::vector<double> home(6, 0.0);
    const std::vector<double> prepare{0.5, -0.8, 0.6, -0.3, 0.0, 0.0};
    const std::vector<double> grasp{0.5, -0.3, 0.2, -0.1, 0.0, 0.0};
    const std::vector<double> place{-0.3, -0.8, 0.5, -0.2, 0.0, 0.0};
    const auto move_arm = [&](const auto& joints, const char* label) {
      moveit_lab::require(arm.setJointValueTarget(joints), "Arm target is outside limits");
      moveit_lab::execute(arm, label);
    };
    const auto move_gripper = [&](double position, const char* label) {
      moveit_lab::require(gripper.setJointValueTarget(std::vector<double>{position, position}),
                          "Gripper target is outside limits");
      moveit_lab::execute(gripper, label);
    };
    move_arm(home, "Home");
    move_arm(prepare, "prepare");
    move_gripper(0.65, "open gripper");
    move_arm(grasp, "grasp");
    move_gripper(0.0, "close gripper");
    move_arm(prepare, "lift");
    move_arm(place, "place");
    move_gripper(0.65, "release");
    move_arm(home, "Home");
    RCLCPP_INFO(node->get_logger(), "序列完成");
  });
}
