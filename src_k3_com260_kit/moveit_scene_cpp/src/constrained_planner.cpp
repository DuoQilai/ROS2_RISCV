#include <moveit_scene_cpp/scene.hpp>
#include <moveit_msgs/msg/constraints.hpp>

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "constrained_planner", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    auto target = cartesian::pose(0.4, 0.1, 0.15);
    target.orientation.w = 0; target.orientation.x = 1;
    cartesian::move(arm, target, "约束运动起点");
    moveit_msgs::msg::PositionConstraint position;
    position.header.frame_id = "base_link"; position.link_name = course_scene::tip; position.weight = 1;
    course_scene::Primitive sphere; sphere.type = sphere.SPHERE; sphere.dimensions = {0.3};
    position.constraint_region.primitives = {sphere};
    position.constraint_region.primitive_poses = {cartesian::pose(0.3, 0, 0.2)};
    moveit_msgs::msg::Constraints constraints;
    const auto follow = [&](const char* description) {
      arm.setStartStateToCurrentState();
      moveit_msgs::msg::RobotTrajectory trajectory;
      const auto fraction = arm.computeCartesianPath(
        {target}, 0.01, 0.0, trajectory, arm.getPathConstraints(), true);
      moveit_lab::require(fraction >= 1.0, "Constrained path incomplete");
      moveit_lab::require(static_cast<bool>(moveit_lab::execute_plan(arm, trajectory)),
                          "Constrained execution failed");
      std::cout << description << ": coverage=" << fraction << std::endl;
      rclcpp::sleep_for(std::chrono::seconds(1));
    };
    constraints.position_constraints = {position};
    arm.setPathConstraints(constraints);
    target.position.y += 0.02;
    follow("球形位置约束");
    arm.clearPathConstraints();

    moveit_msgs::msg::OrientationConstraint orientation;
    orientation.header.frame_id = "base_link"; orientation.link_name = course_scene::tip;
    orientation.orientation = target.orientation; orientation.weight = 1;
    orientation.absolute_x_axis_tolerance = 0.1;
    orientation.absolute_y_axis_tolerance = 0.1;
    orientation.absolute_z_axis_tolerance = 0.1;
    constraints.position_constraints.clear(); constraints.orientation_constraints = {orientation};
    arm.setPathConstraints(constraints);
    target.position.z += 0.02;
    follow("向下姿态约束");
    arm.clearPathConstraints();

    moveit_msgs::msg::JointConstraint joint;
    joint.joint_name = "arm_1_joint"; joint.position = arm.getCurrentJointValues().at(0);
    joint.tolerance_above = 0.1; joint.tolerance_below = 0.1; joint.weight = 1;
    constraints.orientation_constraints.clear(); constraints.joint_constraints = {joint};
    arm.setPathConstraints(constraints);
    target.position.z += 0.02;
    follow("关节约束");
    arm.clearPathConstraints();
    cartesian::home(arm);
  });
}
