#include <moveit_grasp_cpp/grasp.hpp>

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "gripper_control", [](const auto& node) {
    auto gripper = moveit_lab::make_group(node, "gripper");
    for (double angle : {0.65, 0.3, 0.0, 0.06, -0.01, 0.65}) grasp::fingers(gripper, angle);
    gripper.setMaxVelocityScalingFactor(0.3);
    gripper.setMaxAccelerationScalingFactor(0.3);
    gripper.setStartStateToCurrentState();
    moveit_lab::require(gripper.setJointValueTarget(std::vector<double>{0, 0}), "Invalid gripper target");
    moveit_lab::MoveGroup::Plan plan;
    moveit_lab::require(static_cast<bool>(gripper.plan(plan)), "Slow grasp planning failed");
    auto& points = plan.trajectory_.joint_trajectory.points;
    moveit_lab::require(points.size() >= 2, "No gripper trajectory");
    points.resize(points.size() / 2);
    moveit_lab::require(static_cast<bool>(moveit_lab::execute_plan(gripper, plan)), "Half trajectory failed");
    const auto actual = gripper.getCurrentJointValues();
    std::cout << "前半段轨迹结束，关节角: " << actual.at(0) << ',' << actual.at(1) << std::endl;
    grasp::fingers(gripper, 0.65);
  });
}
