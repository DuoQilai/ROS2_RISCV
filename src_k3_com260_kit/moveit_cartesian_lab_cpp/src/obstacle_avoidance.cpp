#include <cmath>
#include <moveit_scene_cpp/scene.hpp>

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "obstacle_avoidance", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    arm.setGoalPositionTolerance(0.02); arm.setGoalOrientationTolerance(0.03);
    course_scene::Scene scene(node);
    course_scene::pause("添加桌子");
    scene.box("table", 0, 0, -0.005, {1, 1.2, 0.01});
    course_scene::pause("添加障碍物 1（圆柱）");
    scene.add(course_scene::object("obstacle1", course_scene::Primitive::CYLINDER,
      {0.3, 0.05}, cartesian::pose(0.3, 0, 0.15)));
    course_scene::pause("添加障碍物 2（方块）");
    scene.box("obstacle2", 0.3, -0.2, 0.15, {0.15, 0.05, 0.3});
    course_scene::pause("添加障碍物 3（方块）");
    scene.box("obstacle3", 0.3, 0.2, 0.15, {0.15, 0.05, 0.3});
    course_scene::pause("改变障碍物颜色");
    moveit_msgs::msg::PlanningScene colors; colors.is_diff = true;
    const std::vector<std::string> ids{"table", "obstacle1", "obstacle2"};
    for (int i = 0; i < 3; ++i) {
      moveit_msgs::msg::ObjectColor color; color.id = ids[i]; color.color.a = 1;
      color.color.r = i == 0; color.color.g = i == 1; color.color.b = i == 2;
      colors.object_colors.push_back(color);
    }
    moveit_lab::require(scene.api.applyPlanningScene(colors), "Cannot set colors");
    course_scene::pause("执行避障规划");
    auto target = cartesian::pose(0.25, -0.4, 0.25);
    target.orientation.z = -std::sin(std::acos(-1.0) / 8);
    target.orientation.w = std::cos(std::acos(-1.0) / 8);
    cartesian::move(arm, target, "避障目标");
    course_scene::pause("移除全部障碍物");
  });
}
