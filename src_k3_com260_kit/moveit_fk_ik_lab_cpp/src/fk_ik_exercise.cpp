#include <cmath>
#include <vector>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include "moveit_fk_ik_lab_cpp/runner.hpp"

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "moveit_fk_ik_exercise", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    geometry_msgs::msg::PoseStamped target;
    target.header.frame_id = "base_link";
    target.header.stamp = node->now();
    target.pose.position.x = 0.3;
    target.pose.position.y = -0.3;
    target.pose.position.z = 0.3;
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, -std::acos(-1.0) / 4);
    target.pose.orientation.x = q.x();
    target.pose.orientation.y = q.y();
    target.pose.orientation.z = q.z();
    target.pose.orientation.w = q.w();
    moveit_lab::require(arm.setPoseTarget(target, "gripper_centor_link"), "Invalid pose target");
    moveit_lab::execute(arm, "pose goal");

    moveit_lab::require(arm.setJointValueTarget(std::vector<double>{-0.9, -1.0, 0.2, 0.9, -0.76, 1.5}),
                        "Arm target is outside joint limits");
    moveit_lab::execute(arm, "joint goal");
    moveit_lab::require(arm.setNamedTarget("Home"), "Missing Home target");
    moveit_lab::execute(arm, "Home");
  });
}
