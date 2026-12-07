#include <vector>
#include "moveit_fk_ik_lab_cpp/runner.hpp"

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "moveit_fk_demo", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    auto gripper = moveit_lab::make_group(node, "gripper");
    for (const auto& positions : std::vector<std::vector<double>>{
             {0.0, 0.0, 0.0, 0.0, 0.0, 0.0},
             {-0.664, -0.775, 0.675, -1.241, -0.473, -1.281}}) {
      moveit_lab::require(arm.setJointValueTarget(positions), "Arm target is outside joint limits");
      moveit_lab::execute(arm, "arm joints");
    }
    for (const auto& positions : std::vector<std::vector<double>>{{0.65, 0.65}, {0.0, 0.0}}) {
      moveit_lab::require(gripper.setJointValueTarget(positions), "Gripper target is outside joint limits");
      moveit_lab::execute(gripper, "gripper joints");
    }
    moveit_lab::require(arm.setNamedTarget("Home"), "Missing Home target");
    moveit_lab::execute(arm, "Home");
    RCLCPP_INFO(node->get_logger(), "FK demo complete");
  });
}
