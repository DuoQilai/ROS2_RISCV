#pragma once
#include <algorithm>
#include <optional>
#include <poll.h>
#include <moveit_cartesian_cpp/paths.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <moveit_msgs/msg/planning_scene_components.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>

namespace course_scene {
using Primitive = shape_msgs::msg::SolidPrimitive;
inline const std::string tip = "gripper_centor_link";
inline const std::vector<std::string> touch_links = {
  tip, "gripper_1_link", "gripper_2_link", "arm_6_link"};
inline void pause(const std::string& prompt) {
  std::cout << prompt << "（按 Enter 继续）" << std::endl;
  pollfd input{0, POLLIN, 0};
  while (moveit_lab::running()) {
    if (poll(&input, 1, 100) <= 0) continue;
    std::string line;
    moveit_lab::require(static_cast<bool>(std::getline(std::cin, line)), "Input closed");
    return;
  }
  throw std::runtime_error("Interrupted while waiting for Enter");
}
inline moveit_msgs::msg::CollisionObject object(const std::string& id, int type,
    const std::vector<double>& dimensions, const geometry_msgs::msg::Pose& pose,
    const std::string& frame = "base_link") {
  moveit_msgs::msg::CollisionObject result;
  result.id = id; result.header.frame_id = frame; result.operation = result.ADD;
  Primitive primitive; primitive.type = type;
  primitive.dimensions.assign(dimensions.begin(), dimensions.end());
  result.primitives = {primitive}; result.primitive_poses = {pose};
  return result;
}
class Scene {
 public:
  moveit::planning_interface::PlanningSceneInterface api;
  explicit Scene(const rclcpp::Node::SharedPtr& node) : api("", false), node_(node) {}
  ~Scene() {
    for (const auto& id : ids_) {
      moveit_msgs::msg::AttachedCollisionObject attached;
      attached.link_name = tip; attached.object.id = id;
      attached.object.operation = attached.object.REMOVE;
      api.applyAttachedCollisionObject(attached);
      moveit_msgs::msg::CollisionObject removed;
      removed.id = id; removed.operation = removed.REMOVE;
      api.applyCollisionObject(removed);
    }
    if (original_matrix_) {
      moveit_msgs::msg::PlanningScene diff;
      diff.is_diff = true; diff.allowed_collision_matrix = *original_matrix_;
      api.applyPlanningScene(diff);
    }
  }
  void add(const moveit_msgs::msg::CollisionObject& item) {
    if (std::find(ids_.begin(), ids_.end(), item.id) == ids_.end()) ids_.push_back(item.id);
    moveit_lab::require(api.applyCollisionObject(item), "Cannot add " + item.id);
  }
  void box(const std::string& id, double x, double y, double z,
           const std::vector<double>& dimensions) {
    add(object(id, Primitive::BOX, dimensions, cartesian::pose(x, y, z)));
  }
  void remove(const std::string& id) {
    moveit_msgs::msg::CollisionObject item;
    item.id = id; item.operation = item.REMOVE;
    moveit_lab::require(api.applyCollisionObject(item), "Cannot remove " + id);
  }
  void allow_gripper_contact(const std::string& id, const std::vector<std::string>& support = {}) {
    auto client = node_->create_client<moveit_msgs::srv::GetPlanningScene>("get_planning_scene");
    moveit_lab::require(client->wait_for_service(std::chrono::seconds(5)), "No planning scene service");
    auto request = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
    request->components.components = moveit_msgs::msg::PlanningSceneComponents::ALLOWED_COLLISION_MATRIX;
    auto future = client->async_send_request(request);
    moveit_lab::require(future.wait_for(std::chrono::seconds(10)) == std::future_status::ready,
                        "Planning scene query timed out");
    auto matrix = future.get()->scene.allowed_collision_matrix;
    if (!original_matrix_) original_matrix_ = matrix;
    auto contacts = touch_links; contacts.insert(contacts.end(), support.begin(), support.end());
    auto names = contacts; names.push_back(id);
    for (const auto& name : names) {
      if (std::find(matrix.entry_names.begin(), matrix.entry_names.end(), name) != matrix.entry_names.end()) continue;
      matrix.entry_names.push_back(name);
      for (auto& row : matrix.entry_values) row.enabled.push_back(false);
      moveit_msgs::msg::AllowedCollisionEntry row;
      row.enabled.resize(matrix.entry_names.size(), false); matrix.entry_values.push_back(row);
    }
    const auto index = [&](const std::string& name) {
      return std::find(matrix.entry_names.begin(), matrix.entry_names.end(), name) - matrix.entry_names.begin();
    };
    for (const auto& link : contacts) {
      matrix.entry_values[index(id)].enabled[index(link)] = true;
      matrix.entry_values[index(link)].enabled[index(id)] = true;
    }
    moveit_msgs::msg::PlanningScene diff;
    diff.is_diff = true; diff.allowed_collision_matrix = matrix;
    moveit_lab::require(api.applyPlanningScene(diff), "Cannot set gripper contact pairs");
  }
  void attach(const std::string& id) {
    moveit_msgs::msg::AttachedCollisionObject item;
    item.link_name = tip; item.object.id = id; item.object.operation = item.object.ADD;
    item.touch_links = touch_links;
    moveit_lab::require(api.applyAttachedCollisionObject(item), "Cannot attach " + id);
    moveit_lab::require(api.getAttachedObjects({id}).count(id) == 1, "Attachment not observed");
    std::cout << "已附着: " << id << std::endl;
  }
  void detach(const std::string& id) {
    moveit_msgs::msg::AttachedCollisionObject item;
    item.link_name = tip; item.object.id = id; item.object.operation = item.object.REMOVE;
    moveit_lab::require(api.applyAttachedCollisionObject(item), "Cannot detach " + id);
    moveit_lab::require(api.getAttachedObjects({id}).empty(), "Object still attached");
    const auto poses = api.getObjectPoses({id});
    moveit_lab::require(poses.count(id) == 1, "Released object missing");
    const auto& p = poses.at(id).position;
    std::cout << "已释放: " << id << " 位置=" << p.x << ',' << p.y << ',' << p.z << std::endl;
  }
 private:
  rclcpp::Node::SharedPtr node_;
  std::vector<std::string> ids_;
  std::optional<moveit_msgs::msg::AllowedCollisionMatrix> original_matrix_;
};
}  // namespace course_scene
