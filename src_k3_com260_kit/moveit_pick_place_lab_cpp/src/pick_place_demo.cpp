#include <moveit_grasp_cpp/grasp.hpp>

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "pick_place_demo", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    auto gripper = moveit_lab::make_group(node, "gripper");
    const std::vector<double> pre{0.3, -0.5, 0.5, -0.2, 0, 0};
    const std::vector<double> pick{0.3, -0.2, 0.1, 0, 0, 0};
    const std::vector<double> pre_place{-0.3, -0.5, 0.5, -0.2, 0, 0};
    const std::vector<double> place{-0.3, -0.2, 0.1, 0, 0, 0};
    auto state = arm.getCurrentState();
    moveit_lab::require(static_cast<bool>(state), "Missing joint state");
    state->setJointGroupPositions("xarm", pick); state->update();
    const auto transform = state->getGlobalLinkTransform(course_scene::tip);
    const auto center = transform * Eigen::Vector3d(0, 0, 0.02);
    const Eigen::Quaterniond orientation(transform.rotation());
    auto pose = cartesian::pose(center.x(), center.y(), center.z());
    pose.orientation.x = orientation.x(); pose.orientation.y = orientation.y();
    pose.orientation.z = orientation.z(); pose.orientation.w = orientation.w();
    course_scene::Scene scene(node);
    scene.box("table", 0, 0, -0.005, {1, 1.2, 0.01});
    scene.add(course_scene::object("target_cube", course_scene::Primitive::BOX, {0.04, 0.04, 0.04}, pose));
    scene.allow_gripper_contact("target_cube");
    const auto joints = [&](const auto& target, const std::string& label) {
      moveit_lab::require(arm.setJointValueTarget(target), "Invalid joint goal");
      moveit_lab::execute(arm, label);
    };
    cartesian::home(arm);
    grasp::fingers(gripper, 0.65);
    joints(pre, "预抓取"); joints(pick, "抓取");
    grasp::fingers(gripper, 0); scene.attach("target_cube");
    joints(pre, "移离抓取点"); joints(pre_place, "预放置"); joints(place, "放置");
    scene.detach("target_cube"); grasp::fingers(gripper, 0.65);
    cartesian::home(arm);
  });
}
