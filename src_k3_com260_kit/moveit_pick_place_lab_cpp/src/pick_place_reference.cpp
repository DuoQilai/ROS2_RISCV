#include <cmath>
#include <moveit_grasp_cpp/grasp.hpp>

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "pick_place_reference", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    auto gripper = moveit_lab::make_group(node, "gripper");
    course_scene::Scene scene(node);
    scene.box("table", 0, 0, -0.005, {1, 1.2, 0.01});
    // COM260: translate the object and its approach by +0.02 m along X.
    scene.box("target", 0.49, 0, 0.115, {0.05, 0.05, 0.23});
    scene.allow_gripper_contact("target", {"table"});
    cartesian::home(arm); grasp::fingers(gripper, 0.65);
    auto target = cartesian::pose(0.49, 0, 0.115);
    auto approach = target; approach.position.x -= 0.12;
    cartesian::move(arm, approach, "沿 X 接近");
    cartesian::follow(arm, {target});
    grasp::fingers(gripper, 0.1); scene.attach("target");
    auto retreat = target; retreat.position.z += 0.1;
    cartesian::follow(arm, {retreat});
    bool placed = false;
    for (double dx : {0.0, 0.005, -0.005, 0.01, -0.01}) {
      for (double dy : {0.0, 0.005, -0.005, 0.01, -0.01}) {
        auto destination = cartesian::pose(0.32 + dx, -0.32 + dy, 0.115);
        destination.orientation.z = -std::sin(std::acos(-1.0) / 8);
        destination.orientation.w = std::cos(std::acos(-1.0) / 8);
        auto above = destination; above.position.z += 0.1;
        arm.setStartStateToCurrentState(); arm.setPoseTarget(above);
        moveit_lab::MoveGroup::Plan plan;
        moveit_lab::require(moveit_lab::running(), "Planning interrupted");
        if (!arm.plan(plan)) continue;
        moveit_lab::require(static_cast<bool>(moveit_lab::execute_plan(arm, plan)), "Pre-place execution failed");
        cartesian::follow(arm, {destination});
        grasp::fingers(gripper, 0.65); scene.detach("target");
        above.position.z = destination.position.z + 0.15;
        cartesian::follow(arm, {above});
        placed = true; break;
      }
      if (placed) break;
    }
    moveit_lab::require(placed, "No feasible placement candidate");
    cartesian::home(arm);
  });
}
