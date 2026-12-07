#include <iomanip>
#include <moveit_msgs/srv/get_position_ik.hpp>
#include "moveit_basics_cpp/service_call.hpp"

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "ik_test_client", [](const auto& node) {
    auto request = std::make_shared<moveit_msgs::srv::GetPositionIK::Request>();
    auto& ik = request->ik_request;
    ik.group_name = "xarm";
    ik.robot_state.joint_state.name = {"arm_1_joint", "arm_2_joint", "arm_3_joint",
                                     "arm_4_joint", "arm_5_joint", "arm_6_joint"};
    ik.robot_state.joint_state.position = {0, 0, 0, 0, 0, 0};
    ik.pose_stamped.header.frame_id = "base_link";
    ik.pose_stamped.pose.position.x = 0.35;
    ik.pose_stamped.pose.position.y = 0.0;
    ik.pose_stamped.pose.position.z = 0.4;
    ik.pose_stamped.pose.orientation.w = 1.0;
    auto result = call_service<moveit_msgs::srv::GetPositionIK>(node, "/compute_ik", request);
    moveit_lab::require(result->error_code.val == result->error_code.SUCCESS,
                        "IK failed: error_code=" + std::to_string(result->error_code.val));
    const auto& joints = result->solution.joint_state;
    moveit_lab::require(joints.name.size() == joints.position.size(), "Invalid IK joint state");
    for (std::size_t i = 0; i < joints.name.size(); ++i)
      std::cout << joints.name[i] << ": " << std::fixed << std::setprecision(4) << joints.position[i] << '\n';
  });
}
