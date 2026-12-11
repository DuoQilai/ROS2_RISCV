#include <moveit_grasp_cpp/grasp.hpp>

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "attach_shapes", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    cartesian::home(arm);
    course_scene::Scene scene(node);
    const auto box = course_scene::object("box_tool", course_scene::Primitive::BOX,
      {0.04, 0.04, 0.08}, cartesian::pose(0, 0, 0.04), course_scene::tip);
    const auto cylinder = course_scene::object("cylinder_tool", course_scene::Primitive::CYLINDER,
      {0.08, 0.02}, cartesian::pose(0, 0, 0.04), course_scene::tip);
    for (const auto& object : {box, cylinder}) {
      scene.add(object); scene.attach(object.id);
      cartesian::move(arm, cartesian::pose(0.4, 0, 0.35), "携带物体运动");
      cartesian::home(arm); scene.detach(object.id); scene.remove(object.id);
    }
  });
}
