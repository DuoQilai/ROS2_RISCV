#include <moveit_scene_cpp/scene.hpp>

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "obstacle_demo", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    arm.setGoalPositionTolerance(0.02); arm.setGoalOrientationTolerance(0.03);
    cartesian::home(arm);
    course_scene::Scene scene(node);
    scene.box("table", 0, 0, -0.005, {1, 1.2, 0.01});
    scene.add(course_scene::object("sphere_obs", course_scene::Primitive::SPHERE,
      {0.12}, cartesian::pose(0.3, 0.15, 0.12)));
    scene.box("box_obs", 0.3, -0.15, 0.2, {0.25, 0.05, 0.4});
    moveit_msgs::msg::PlanningScene colors; colors.is_diff = true;
    const auto color = [&](const std::string& id, float red, float green, float blue) {
      moveit_msgs::msg::ObjectColor item; item.id = id;
      item.color.r = red; item.color.g = green; item.color.b = blue; item.color.a = 1;
      colors.object_colors.push_back(item);
    };
    color("table", 0.6, 0.4, 0.2);
    color("sphere_obs", 0.8, 0, 0.9);
    color("box_obs", 0.8, 0.8, 0);
    moveit_lab::require(scene.api.applyPlanningScene(colors), "Cannot set obstacle colors");
    // COM260: keep the target behind the box within the reachable region.
    auto target = cartesian::pose(0.30, -0.25, 0.25);
    target.orientation.w = 0; target.orientation.x = 1;
    moveit_lab::require(arm.setPoseTarget(target), "Invalid obstacle target");
    moveit_lab::MoveGroup::Plan plan;
    bool planned = false;
    for (int attempt = 0; attempt < 5 && !planned; ++attempt) {
      moveit_lab::require(moveit_lab::running(), "Planning interrupted");
      arm.setStartStateToCurrentState();
      planned = static_cast<bool>(arm.plan(plan));
    }
    moveit_lab::require(planned, "All five obstacle planning attempts failed");
    moveit_lab::require(static_cast<bool>(moveit_lab::execute_plan(arm, plan)), "Execution failed");
    std::cout << "绕过球体和盒体\n";
    rclcpp::sleep_for(std::chrono::seconds(2));
  });
}
