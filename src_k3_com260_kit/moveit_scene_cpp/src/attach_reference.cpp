#include <cmath>
#include <moveit_scene_cpp/scene.hpp>

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "attach_reference", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    cartesian::home(arm);
    course_scene::Scene scene(node);
    course_scene::pause("添加场景物体");
    scene.box("table", 0, 0, -0.005, {1, 1.2, 0.01});
    scene.add(course_scene::object("sphere", course_scene::Primitive::SPHERE,
      {0.12}, cartesian::pose(0.3, 0.2, 0.12)));
    scene.box("box", 0.3, -0.2, 0.2, {0.25, 0.05, 0.4});
    course_scene::pause("附着工具");
    scene.add(course_scene::object("tool", course_scene::Primitive::BOX,
      {0.025, 0.025, 0.16}, cartesian::pose(-0.01, 0, 0), course_scene::tip));
    scene.attach("tool");
    course_scene::pause("携带工具运动");
    auto target = cartesian::pose(0.25, -0.4, 0.25);
    target.orientation.z = -std::sin(std::acos(-1.0) / 8);
    target.orientation.w = std::cos(std::acos(-1.0) / 8);
    cartesian::move(arm, target, "工具目标");
    moveit_lab::require(arm.setNamedTarget("Down"), "Missing Down target");
    moveit_lab::execute(arm, "Down");
    cartesian::home(arm);
    course_scene::pause("分离工具"); scene.detach("tool");
    course_scene::pause("移除场景物体");
  });
}
