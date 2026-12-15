#include <moveit_scene_cpp/scene.hpp>

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "obstacle_avoidance", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    cartesian::home(arm);
    course_scene::Scene scene(node);
    scene.box("table", 0, 0, -0.01, {0.8, 0.6, 0.02});
    scene.box("left_obstacle", 0.3, -0.2, 0.15, {0.1, 0.1, 0.3});
    scene.box("right_obstacle", 0.3, 0.2, 0.15, {0.1, 0.1, 0.3});
    arm.setPlannerId("RRTConnectkConfigDefault"); arm.setPlanningTime(5);
    moveit_lab::require(arm.setPoseTarget(cartesian::pose(0.4, 0, 0.25)), "Invalid target");
    for (int attempt = 0; attempt < 5; ++attempt) {
      moveit_lab::require(moveit_lab::running(), "Planning interrupted");
      arm.setStartStateToCurrentState();
      moveit_lab::MoveGroup::Plan plan;
      if (!arm.plan(plan)) continue;
      moveit_lab::require(static_cast<bool>(moveit_lab::execute_plan(arm, plan)), "Execution failed");
      std::cout << "避障执行成功" << std::endl;
      rclcpp::sleep_for(std::chrono::seconds(2));
      return;
    }
    throw std::runtime_error("All five obstacle planning attempts failed");
  });
}
