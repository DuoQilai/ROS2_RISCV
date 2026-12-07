#include <algorithm>
#include <moveit_msgs/srv/apply_planning_scene.hpp>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include "moveit_basics_cpp/service_call.hpp"

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "obstacle_manager", [](const auto& node) {
    const auto operation = node->get_parameter("operation").as_string();
    moveit_lab::require(operation == "add" || operation == "remove", "operation must be add or remove");
    moveit_msgs::msg::CollisionObject object;
    object.id = node->get_parameter("object_id").as_string();
    object.header.frame_id = "base_link";
    object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
    if (operation == "add") {
      const auto shape = node->get_parameter("shape").as_string();
      const auto position = node->get_parameter("position").as_double_array();
      moveit_lab::require(position.size() == 3, "position requires x, y, z");
      shape_msgs::msg::SolidPrimitive primitive;
      if (shape == "box") primitive.type = primitive.BOX;
      else if (shape == "cylinder") primitive.type = primitive.CYLINDER;
      else if (shape == "sphere") primitive.type = primitive.SPHERE;
      else throw std::runtime_error("shape must be box, cylinder or sphere");
      const auto values = node->get_parameter("dimensions").as_double_array();
      primitive.dimensions.assign(values.begin(), values.end());
      const std::size_t dimensions = shape == "box" ? 3 : (shape == "cylinder" ? 2 : 1);
      moveit_lab::require(primitive.dimensions.size() == dimensions &&
                          std::all_of(primitive.dimensions.begin(), primitive.dimensions.end(), [](double x) { return x > 0; }),
                          "Invalid shape dimensions");
      geometry_msgs::msg::Pose pose;
      pose.position.x = position[0];
      pose.position.y = position[1];
      pose.position.z = position[2];
      pose.orientation.w = 1;
      object.operation = object.ADD;
      object.primitives.push_back(primitive);
      object.primitive_poses.push_back(pose);
    }
    auto update = std::make_shared<moveit_msgs::srv::ApplyPlanningScene::Request>();
    update->scene.is_diff = true;
    update->scene.robot_state.is_diff = true;
    update->scene.world.collision_objects = {object};
    moveit_lab::require(call_service<moveit_msgs::srv::ApplyPlanningScene>(
        node, "/apply_planning_scene", update)->success, "Scene update failed");
    auto query = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
    query->components.components = moveit_msgs::msg::PlanningSceneComponents::WORLD_OBJECT_NAMES;
    const auto result = call_service<moveit_msgs::srv::GetPlanningScene>(node, "/get_planning_scene", query);
    const auto& objects = result->scene.world.collision_objects;
    const bool present = std::any_of(objects.begin(), objects.end(),
                                    [&](const auto& item) { return item.id == object.id; });
    moveit_lab::require(present == (operation == "add"), "Scene update was not observed");
    std::cout << "object=" << object.id << " operation=" << operation << " present=" << present << '\n';
  });
}
