#include <map>
#include <moveit_fk_ik_lab_cpp/runner.hpp>

int main(int argc, char** argv)
{
  return moveit_lab::run(argc, argv, "goal_targets", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    arm.setGoalPositionTolerance(0.01);
    arm.setGoalOrientationTolerance(0.01);
    arm.setMaxVelocityScalingFactor(0.5);
    arm.setMaxAccelerationScalingFactor(0.5);
    arm.setPlannerId("RRTConnectkConfigDefault");
    arm.setPlanningTime(5.0);
    moveit_lab::require(arm.setJointValueTarget(std::vector<double>{0.5, -0.3, 0.2, 0.0, 0.0, 0.0}),
                        "Joint target is outside limits");
    moveit_lab::execute(arm, "joint list");
    const std::map<std::string, double> joints{{"arm_1_joint", 0.5}, {"arm_2_joint", -0.3},
      {"arm_3_joint", 0.2}, {"arm_4_joint", 0.0}, {"arm_5_joint", 0.0}, {"arm_6_joint", 0.0}};
    moveit_lab::require(arm.setJointValueTarget(joints), "Joint dictionary is outside limits");
    moveit_lab::execute(arm, "joint dictionary");
    moveit_lab::require(arm.setNamedTarget("Home"), "Home target is missing");
    moveit_lab::execute(arm, "Home");
    geometry_msgs::msg::Pose pose;
    pose.position.x = 0.4;
    pose.position.y = 0.1;
    pose.position.z = 0.3;
    pose.orientation.x = 1.0;  // RPY = (pi, 0, 0).
    pose.orientation.w = 0.0;
    moveit_lab::require(arm.setPoseTarget(pose, "gripper_centor_link"), "Invalid pose target");
    moveit_lab::execute(arm, "pose target");
    const auto state = arm.getCurrentState(5.0);
    moveit_lab::require(state != nullptr, "No current joint state received");
    for (const auto& name : arm.getJointNames())
      RCLCPP_INFO(node->get_logger(), "%s: %.6f", name.c_str(), state->getVariablePosition(name));
    const auto position = arm.getCurrentPose("gripper_centor_link").pose.position;
    RCLCPP_INFO(node->get_logger(), "末端位置: (%.3f, %.3f, %.3f)", position.x, position.y, position.z);
  });
}
