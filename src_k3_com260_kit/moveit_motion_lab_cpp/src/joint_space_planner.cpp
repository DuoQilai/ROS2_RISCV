#include <moveit_fk_ik_lab_cpp/runner.hpp>

int main(int argc, char** argv)
{
  return moveit_lab::run(argc, argv, "joint_space_planner", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    const std::vector<std::vector<double>> targets{
      {0.0, 0.0, 0.0, 0.0, 0.0, 0.0},
      {0.5, -0.3, 0.2, 0.0, 0.0, 0.0},
      {-0.3, -0.8, 0.5, -0.2, 0.0, 0.0},
      {0.0, -1.2, 1.0, -0.5, 0.3, 0.0},
      {0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
    for (std::size_t i = 0; i < targets.size(); ++i) {
      moveit_lab::require(arm.setJointValueTarget(targets[i]), "Joint target is outside limits");
      moveit_lab::execute(arm, "joint sequence " + std::to_string(i + 1));
    }
    RCLCPP_INFO(node->get_logger(), "关节运动序列完成");
  });
}
