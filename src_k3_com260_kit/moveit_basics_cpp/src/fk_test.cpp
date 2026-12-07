#include <iomanip>
#include <moveit_msgs/srv/get_position_fk.hpp>
#include "moveit_basics_cpp/service_call.hpp"

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "fk_test_client", [](const auto& node) {
    auto request = std::make_shared<moveit_msgs::srv::GetPositionFK::Request>();
    request->header.frame_id = "base_link";
    request->fk_link_names = {"gripper_centor_link"};
    request->robot_state.joint_state.name = {"arm_1_joint", "arm_2_joint", "arm_3_joint",
                                           "arm_4_joint", "arm_5_joint", "arm_6_joint"};
    request->robot_state.joint_state.position = {0.5, -0.3, 0.2, 0, 0, 0};
    auto result = call_service<moveit_msgs::srv::GetPositionFK>(node, "/compute_fk", request);
    moveit_lab::require(result->error_code.val == result->error_code.SUCCESS && !result->pose_stamped.empty(),
                        "FK failed: error_code=" + std::to_string(result->error_code.val));
    for (const auto& pose : result->pose_stamped)
      std::cout << std::fixed << std::setprecision(4) << "末端位置: x=" << pose.pose.position.x
                << ", y=" << pose.pose.position.y << ", z=" << pose.pose.position.z << '\n';
  });
}
