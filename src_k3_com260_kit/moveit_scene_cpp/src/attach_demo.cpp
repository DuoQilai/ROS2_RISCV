#include <moveit_scene_cpp/scene.hpp>

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "attach_demo", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    cartesian::home(arm);
    course_scene::Scene scene(node);
    scene.add(course_scene::object("tool", course_scene::Primitive::BOX,
      {0.04, 0.04, 0.1}, cartesian::pose(0, 0, 0.05), course_scene::tip));
    scene.attach("tool");
    cartesian::move(arm, cartesian::pose(0.4, 0, 0.35), "携带附着物运动");
    cartesian::home(arm);
    scene.detach("tool");
    rclcpp::sleep_for(std::chrono::seconds(2));
  });
}
