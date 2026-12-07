#include <moveit/planning_scene/planning_scene.h>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include "moveit_basics_cpp/service_call.hpp"

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "collision_check_demo", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    using Components = moveit_msgs::msg::PlanningSceneComponents;
    auto query = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
    query->components.components = Components::ROBOT_STATE | Components::ROBOT_STATE_ATTACHED_OBJECTS |
        Components::WORLD_OBJECT_GEOMETRY | Components::OCTOMAP | Components::TRANSFORMS |
        Components::ALLOWED_COLLISION_MATRIX | Components::LINK_PADDING_AND_SCALING;
    auto response = call_service<moveit_msgs::srv::GetPlanningScene>(node, "/get_planning_scene", query);
    planning_scene::PlanningScene scene(arm.getRobotModel());
    moveit_lab::require(scene.setPlanningSceneMsg(response->scene), "Failed to load the planning scene");
    auto state = scene.getCurrentState();
    if (node->has_parameter("joint_positions")) {
      const auto positions = node->get_parameter("joint_positions").as_double_array();
      moveit_lab::require(positions.size() == arm.getVariableCount(), "Expected six joint_positions");
      state.setJointGroupPositions("xarm", positions);
      state.update();
    }
    collision_detection::CollisionRequest request;
    request.contacts = true;
    request.max_contacts = 10;
    collision_detection::CollisionResult result;
    scene.checkCollision(request, result, state);
    std::cout << "collision=" << std::boolalpha << result.collision
              << " contacts=" << result.contact_count << '\n';
    for (const auto& [pair, contacts] : result.contacts)
      std::cout << pair.first << " <-> " << pair.second << " contacts=" << contacts.size() << '\n';
  });
}
