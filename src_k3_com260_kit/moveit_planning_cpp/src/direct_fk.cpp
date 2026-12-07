#include <moveit/robot_state/robot_state.h>
#include <moveit_fk_ik_lab_cpp/runner.hpp>

int main(int argc, char** argv)
{
  return moveit_lab::run(argc, argv, "direct_fk", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    const auto model = arm.getRobotModel();
    const auto* group = model->getJointModelGroup("xarm");
    const auto print_pose = [&](moveit::core::RobotState& state, const char* label) {
      state.update();
      const auto& transform = state.getGlobalLinkTransform("gripper_centor_link");
      const auto position = transform.translation();
      const Eigen::Quaterniond orientation(transform.rotation());
      RCLCPP_INFO(node->get_logger(), "%s: xyz=(%.6f, %.6f, %.6f), xyzw=(%.6f, %.6f, %.6f, %.6f)",
                  label, position.x(), position.y(), position.z(),
                  orientation.x(), orientation.y(), orientation.z(), orientation.w());
    };
    moveit::core::RobotState state(model);
    state.setToDefaultValues();
    print_pose(state, "默认状态");
    state.setJointGroupPositions(group, std::vector<double>{0.5, -0.3, 0.2, 0.0, 0.0, 0.0});
    print_pose(state, "给定关节目标");
    const auto current = arm.getCurrentState(5.0);
    moveit_lab::require(current != nullptr, "No current joint state received");
    print_pose(*current, "当前反馈状态");
  });
}
