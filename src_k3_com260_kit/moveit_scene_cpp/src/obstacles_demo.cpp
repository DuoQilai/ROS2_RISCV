#include <cmath>
#include <moveit_scene_cpp/scene.hpp>

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "obstacles_demo", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    cartesian::home(arm);
    course_scene::Scene scene(node);
    course_scene::pause("添加桌子");
    scene.box("table", 0, 0, -0.005, {1, 1.2, 0.01});
    course_scene::pause("添加球体");
    scene.add(course_scene::object("sphere", course_scene::Primitive::SPHERE,
      {0.12}, cartesian::pose(0.3, 0.2, 0.12)));
    course_scene::pause("添加盒体");
    scene.box("box", 0.3, -0.2, 0.2, {0.25, 0.05, 0.4});
    moveit_msgs::msg::PlanningScene colors; colors.is_diff = true;
    for (const auto& id : {"box", "sphere"}) {
      moveit_msgs::msg::ObjectColor color; color.id = id;
      color.color.r = 0.8; color.color.a = 1;
      color.color.g = std::string(id) == "box" ? 0.8 : 0;
      color.color.b = std::string(id) == "sphere" ? 0.9 : 0;
      colors.object_colors.push_back(color);
    }
    moveit_lab::require(scene.api.applyPlanningScene(colors), "Cannot set colors");
    course_scene::pause("执行避障规划");
    auto target = cartesian::pose(0.25, -0.4, 0.25);
    target.orientation.z = -std::sin(std::acos(-1.0) / 8);
    target.orientation.w = std::cos(std::acos(-1.0) / 8);
    arm.setPoseTarget(target);
    moveit_lab::MoveGroup::Plan plan;
    bool planned = false;
    for (int attempt = 0; attempt < 5 && !planned; ++attempt) {
      moveit_lab::require(moveit_lab::running(), "Planning interrupted");
      arm.setStartStateToCurrentState();
      planned = static_cast<bool>(arm.plan(plan));
    }
    moveit_lab::require(planned, "All five obstacle planning attempts failed");
    moveit_lab::require(static_cast<bool>(moveit_lab::execute_plan(arm, plan)), "Execution failed");
    rclcpp::sleep_for(std::chrono::seconds(1));
    cartesian::home(arm);
    course_scene::pause("移除障碍物");
  });
}
