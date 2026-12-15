#include <moveit_grasp_cpp/grasp.hpp>

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "pick_and_place", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    auto gripper = moveit_lab::make_group(node, "gripper");
    arm.setGoalPositionTolerance(0.01); arm.setGoalOrientationTolerance(0.02);
    arm.setMaxVelocityScalingFactor(0.5); arm.setMaxAccelerationScalingFactor(0.3);
    course_scene::Scene scene(node);
    scene.box("table", 0, 0, -0.01, {0.8, 0.6, 0.02});
    cartesian::home(arm);
    // COM260: move the original grasp X from 0.30 m to 0.35 m.
    const auto target = grasp::down(0.35, 0.1, 0.15);
    scene.box("target_object", 0.35, 0.1, 0.11, {0.04, 0.04, 0.08});
    scene.allow_gripper_contact("target_object");
    grasp::pick(arm, gripper, scene, "target_object", target);
    grasp::place(arm, gripper, scene, "target_object", grasp::down(0.3, -0.2, 0.15));
    cartesian::home(arm);
    std::cout << "抓取与放置完成" << std::endl;
  });
}
