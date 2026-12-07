#include <cmath>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include "moveit_fk_ik_lab_cpp/runner.hpp"

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "moveit_ik_demo", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    moveit_lab::require(arm.setNamedTarget("Home"), "Missing Home target");
    moveit_lab::execute(arm, "Home");

    geometry_msgs::msg::PoseStamped target;
    target.header.frame_id = "base_link";
    target.pose.position.y = 0.1;
    target.pose.position.z = 0.25;
    tf2::Quaternion q;
    q.setRPY(0.0, std::acos(-1.0) / 2, 0.0);
    target.pose.orientation.x = q.x();
    target.pose.orientation.y = q.y();
    target.pose.orientation.z = q.z();
    target.pose.orientation.w = q.w();
    for (double x : {0.3, 0.35}) {
      target.header.stamp = node->now();
      target.pose.position.x = x;
      moveit_lab::require(arm.setPoseTarget(target, "gripper_centor_link"), "Invalid pose target");
      moveit_lab::execute(arm, "pose x=" + std::to_string(x));
    }
    moveit_lab::require(arm.setNamedTarget("Home"), "Missing Home target");
    moveit_lab::execute(arm, "Home");
    RCLCPP_INFO(node->get_logger(), "IK demo complete");
  });
}
