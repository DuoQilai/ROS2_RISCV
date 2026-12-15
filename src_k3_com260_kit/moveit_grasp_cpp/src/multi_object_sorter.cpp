#include <map>
#include <moveit_grasp_cpp/grasp.hpp>

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "multi_object_sorter", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    auto gripper = moveit_lab::make_group(node, "gripper");
    arm.setMaxVelocityScalingFactor(0.5); arm.setMaxAccelerationScalingFactor(0.3);
    course_scene::Scene scene(node);
    scene.box("table", 0, 0, -0.01, {0.8, 0.6, 0.02});
    const std::map<std::string, geometry_msgs::msg::Pose> zones{
      {"red_zone", grasp::down(0.35, -0.2, 0.15)},
      {"blue_zone", grasp::down(0.4, -0.1, 0.15)},
      {"default", grasp::down(0.4, 0.1, 0.15)}};
    for (const std::string id : {"red_cube", "blue_cube", "plain_cube"}) {
      const auto target = grasp::down(0.35, 0.1, 0.15);
      scene.box(id, 0.35, 0.1, 0.11, {0.04, 0.04, 0.08});
      scene.allow_gripper_contact(id);
      grasp::pick(arm, gripper, scene, id, target);
      const std::string zone = id.find("red") != std::string::npos ? "red_zone" :
        id.find("blue") != std::string::npos ? "blue_zone" : "default";
      grasp::place(arm, gripper, scene, id, zones.at(zone));
      std::cout << id << " -> " << zone << std::endl;
      scene.remove(id);
    }
    cartesian::home(arm);
  });
}
