#include <array>
#include <cmath>
#include <Eigen/Geometry>
#include <iostream>
#include <geometry_msgs/msg/pose.hpp>

using Pose = geometry_msgs::msg::Pose;
Pose make_pose(double x, double y, double z) {
  Pose pose; pose.position.x = x; pose.position.y = y; pose.position.z = z;
  pose.orientation.w = 1;
  return pose;
}
std::array<Pose, 2> grasp_and_approach(const Pose& object,
    double distance = 0.1, double height_offset = 0.0) {
  auto grasp = object; grasp.position.z += height_offset;
  auto approach = grasp; approach.position.z += distance;
  return {grasp, approach};
}
std::array<Pose, 3> top_grasp(const Pose& object, double depth = 0.05) {
  auto grasp = object;
  grasp.orientation.w = 0; grasp.orientation.x = 1;
  grasp.position.z += depth;
  auto approach = grasp; approach.position.z += 0.1;
  auto retreat = grasp; retreat.position.z += 0.15;
  return {grasp, approach, retreat};
}
std::array<Pose, 3> side_grasp(const Pose& object, char direction) {
  auto grasp = object;
  grasp.orientation.w = std::sqrt(0.5);
  if (direction == 'x') grasp.orientation.y = std::sqrt(0.5);
  else grasp.orientation.x = std::sqrt(0.5);
  auto approach = grasp;
  if (direction == 'x') approach.position.x -= 0.1;
  else approach.position.y -= 0.1;
  return {grasp, approach, approach};
}
Eigen::Isometry3d to_transform(const Pose& pose) {
  const auto& q = pose.orientation;
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  transform.linear() = Eigen::Quaterniond(q.w, q.x, q.y, q.z).toRotationMatrix();
  transform.translation() = Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z);
  return transform;
}
Pose to_pose(const Eigen::Isometry3d& transform) {
  const auto& p = transform.translation();
  auto pose = make_pose(p.x(), p.y(), p.z());
  const Eigen::Quaterniond q(transform.rotation());
  pose.orientation.x = q.x(); pose.orientation.y = q.y();
  pose.orientation.z = q.z(); pose.orientation.w = q.w();
  return pose;
}
int main() {
  const auto object = make_pose(0.4, 0.1, 0.15);
  const auto basic = grasp_and_approach(object);
  if (std::abs(basic[1].position.z - basic[0].position.z - 0.1) > 1e-12) return 1;
  for (const auto& poses : {top_grasp(object), side_grasp(object, 'x'), side_grasp(object, 'y')}) {
    for (const auto& pose : poses) {
      std::cout << pose.position.x << ',' << pose.position.y << ',' << pose.position.z << '\n';
      const double error = (to_transform(to_pose(to_transform(pose))).matrix() - to_transform(pose).matrix()).norm();
      if (error > 1e-12) return 1;
    }
  }
  std::cout << "位姿矩阵往返检查通过\n";
}
