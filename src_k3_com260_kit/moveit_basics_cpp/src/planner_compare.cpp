#include <cmath>
#include <iomanip>
#include <utility>
#include <vector>
#include "moveit_fk_ik_lab_cpp/runner.hpp"

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "custom_planner_demo", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    auto start = arm.getCurrentState(10);
    moveit_lab::require(start != nullptr, "No current robot state");
    arm.setPlanningTime(10.0);
    arm.setNumPlanningAttempts(100);
    bool all_succeeded = true;
    for (const auto& [id, type] : std::vector<std::pair<std::string, std::string>>{
             {"RRTConnectkConfigDefault", "geometric::RRTConnect"},
             {"PRMkConfigDefault", "geometric::PRM"},
             {"RRTstarkConfigDefault", "geometric::RRTstar"}}) {
      const auto params = arm.getPlannerParams(id, "xarm");
      moveit_lab::require(params.count("type") && params.at("type") == type,
                          "Planner is not configured: " + id);
      arm.setPlannerId(id);
      arm.setStartState(*start);
      moveit_lab::require(arm.setJointValueTarget(std::vector<double>{0, 0.5, -0.5, 0, 0, 0}),
                          "Joint goal is outside limits");
      moveit_lab::MoveGroup::Plan plan;
      const auto result = arm.plan(plan);
      moveit_lab::require(moveit_lab::running(), "Planning interrupted");
      const auto& points = plan.trajectory_.joint_trajectory.points;
      const bool success = static_cast<bool>(result) && !points.empty();
      double length = 0;
      for (std::size_t i = 1; i < points.size(); ++i) {
        double squared = 0;
        for (std::size_t j = 0; j < points[i].positions.size(); ++j)
          squared += std::pow(points[i].positions[j] - points[i - 1].positions[j], 2);
        length += std::sqrt(squared);
      }
      std::cout << std::fixed << std::setprecision(6) << "planner=" << id
                << " code=" << result.val << " success=" << success
                << " planning_seconds=" << (success ? plan.planning_time_ : 0.0)
                << " trajectory_seconds=" << (success ? rclcpp::Duration(points.back().time_from_start).seconds() : 0.0)
                << " joint_path_length=" << length << " points=" << points.size() << '\n';
      all_succeeded &= success;
      if (success) {
        const auto executed = moveit_lab::execute_plan(arm, plan);
        moveit_lab::require(static_cast<bool>(executed), "Execution failed for " + id);
        std::cout << "planner=" << id << " execute_code=" << executed.val << '\n';
        if (id != "RRTstarkConfigDefault") {
          arm.setPlannerId("RRTConnectkConfigDefault");
          moveit_lab::require(arm.setJointValueTarget(*start), "Comparison start is outside limits");
          moveit_lab::execute(arm, "return to comparison start");
        }
      }
    }
    moveit_lab::require(all_succeeded, "At least one planner failed");
  });
}
