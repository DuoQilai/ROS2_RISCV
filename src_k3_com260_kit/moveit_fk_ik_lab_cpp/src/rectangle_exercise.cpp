#include <vector>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include "moveit_fk_ik_lab_cpp/runner.hpp"

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "moveit_rectangle_demo", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    moveit_lab::require(arm.setEndEffectorLink("gripper_centor_link"), "Missing end-effector link");
    moveit_lab::require(arm.setNamedTarget("Home"), "Missing Home target");
    moveit_lab::execute(arm, "Home");

    geometry_msgs::msg::PoseStamped target;
    target.header.frame_id = "base_link";
    target.header.stamp = node->now();
    target.pose.position.x = 0.38;
    target.pose.position.z = 0.42;
    target.pose.orientation.w = 1.0;
    moveit_lab::require(arm.setPoseTarget(target, "gripper_centor_link"), "Invalid rectangle start");
    moveit_lab::execute(arm, "rectangle start");

    const auto start = arm.getCurrentPose("gripper_centor_link").pose;
    auto waypoint = start;
    std::vector<geometry_msgs::msg::Pose> waypoints{waypoint};
    waypoint.position.x += 0.12;
    waypoints.push_back(waypoint);
    waypoint.position.z -= 0.2;
    waypoints.push_back(waypoint);
    waypoint.position.x -= 0.12;
    waypoints.push_back(waypoint);
    waypoints.push_back(start);

    arm.setStartStateToCurrentState();
    moveit_msgs::msg::RobotTrajectory trajectory;
    moveit_msgs::msg::MoveItErrorCodes error;
    const double fraction = arm.computeCartesianPath(waypoints, 0.01, 0.0, trajectory, true, &error);
    moveit_lab::require(error.val == moveit_msgs::msg::MoveItErrorCodes::SUCCESS && fraction >= 0.999,
                        "Cartesian planning incomplete: " + std::to_string(fraction));
    const auto executed = moveit_lab::execute_plan(arm, trajectory);
    moveit_lab::require(static_cast<bool>(executed), "Cartesian execution failed: " + std::to_string(executed.val));
    RCLCPP_INFO(node->get_logger(), "Cartesian fraction: %.6f", fraction);
    moveit_lab::require(arm.setNamedTarget("Home"), "Missing Home target");
    moveit_lab::execute(arm, "Home");
  });
}
