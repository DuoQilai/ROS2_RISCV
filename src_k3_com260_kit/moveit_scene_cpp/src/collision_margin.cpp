#include <moveit/planning_scene/planning_scene.h>
#include <moveit_scene_cpp/scene.hpp>

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "collision_margin", [](const rclcpp::Node::SharedPtr& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    auto state = arm.getCurrentState();
    moveit_lab::require(static_cast<bool>(state), "No current joint state");
    auto client = node->create_client<moveit_msgs::srv::GetPlanningScene>("get_planning_scene");
    moveit_lab::require(client->wait_for_service(std::chrono::seconds(5)), "No planning scene service");
    auto request = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
    using Components = moveit_msgs::msg::PlanningSceneComponents;
    request->components.components = Components::ROBOT_STATE | Components::ROBOT_STATE_ATTACHED_OBJECTS |
      Components::WORLD_OBJECT_GEOMETRY | Components::ALLOWED_COLLISION_MATRIX |
      Components::LINK_PADDING_AND_SCALING | Components::TRANSFORMS | Components::OCTOMAP;
    auto future = client->async_send_request(request);
    moveit_lab::require(future.wait_for(std::chrono::seconds(10)) == std::future_status::ready,
                        "Scene query timed out");
    planning_scene::PlanningScene scene(arm.getRobotModel());
    scene.setPlanningSceneMsg(future.get()->scene);
    scene.getCollisionEnvNonConst()->setPadding(0.02);
    collision_detection::CollisionRequest check; check.contacts = true;
    collision_detection::CollisionResult result;
    scene.checkCollision(check, result, *state);
    std::cout << "padding=0.02 collision=" << result.collision
              << " contacts=" << result.contact_count << std::endl;
  });
}
