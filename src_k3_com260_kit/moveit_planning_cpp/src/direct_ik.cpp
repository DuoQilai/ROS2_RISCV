#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit_fk_ik_lab_cpp/runner.hpp>

int main(int argc, char** argv)
{
  return moveit_lab::run(argc, argv, "direct_ik", [](const auto& node) {
    robot_model_loader::RobotModelLoader loader(node, "robot_description");
    const auto model = loader.getModel();
    moveit_lab::require(model != nullptr, "Robot model is unavailable");
    const auto* group = model->getJointModelGroup("xarm");
    moveit_lab::require(group != nullptr, "xarm group is missing");
    moveit::core::RobotState state(model);
    state.setToDefaultValues();
    geometry_msgs::msg::Pose target;
    target.position.x = 0.4;
    target.position.y = 0.2;
    target.position.z = 0.2;
    target.orientation.x = 1.0;  // RPY = (pi, 0, 0).
    target.orientation.w = 0.0;
    moveit_lab::require(state.setFromIK(group, target, "gripper_centor_link", 0.1), "Direct IK failed");
    for (const auto& name : group->getVariableNames())
      RCLCPP_INFO(node->get_logger(), "%s: %.6f", name.c_str(), state.getVariablePosition(name));
    state.update();
    const auto& pose = state.getGlobalLinkTransform("gripper_centor_link");
    const auto position = pose.translation();
    const Eigen::Quaterniond orientation(pose.rotation());
    RCLCPP_INFO(node->get_logger(), "FK回代: xyz=(%.6f, %.6f, %.6f), xyzw=(%.6f, %.6f, %.6f, %.6f)",
                position.x(), position.y(), position.z(), orientation.x(), orientation.y(), orientation.z(), orientation.w());
  });
}
