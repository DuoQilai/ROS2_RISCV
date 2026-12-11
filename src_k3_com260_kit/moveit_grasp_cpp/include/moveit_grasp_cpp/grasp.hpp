#pragma once
#include <moveit_scene_cpp/scene.hpp>

namespace grasp {
inline void fingers(moveit_lab::MoveGroup& gripper, double angle) {
  moveit_lab::require(gripper.setJointValueTarget(std::vector<double>{angle, angle}),
                      "Gripper target outside joint limits");
  moveit_lab::execute(gripper, "夹爪目标: " + std::to_string(angle) + " rad");
  const auto actual = gripper.getCurrentJointValues();
  std::cout << "夹爪反馈: " << actual.at(0) << ',' << actual.at(1) << std::endl;
}
inline geometry_msgs::msg::Pose down(double x, double y, double z) {
  auto pose = cartesian::pose(x, y, z);
  pose.orientation.w = 0; pose.orientation.x = 1;
  return pose;
}
inline void pick(moveit_lab::MoveGroup& arm, moveit_lab::MoveGroup& gripper,
                 course_scene::Scene& scene, const std::string& id,
                 const geometry_msgs::msg::Pose& target) {
  fingers(gripper, 0.65);
  auto above = target; above.position.z += 0.12;
  cartesian::move(arm, above, "预抓取");
  cartesian::move(arm, target, "下降抓取");
  fingers(gripper, 0);
  scene.attach(id);
  above.position.z = target.position.z + 0.1;
  cartesian::move(arm, above, "提起物体");
}
inline void place(moveit_lab::MoveGroup& arm, moveit_lab::MoveGroup& gripper,
                  course_scene::Scene& scene, const std::string& id,
                  const geometry_msgs::msg::Pose& target) {
  auto above = target; above.position.z += 0.1;
  cartesian::move(arm, above, "预放置");
  cartesian::move(arm, target, "下降放置");
  fingers(gripper, 0.65);
  scene.detach(id);
  cartesian::move(arm, above, "撤离放置点");
}
}  // namespace grasp
