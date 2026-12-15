#include <thread>
#include <std_srvs/srv/trigger.hpp>
#include <moveit_grasp_cpp/grasp.hpp>

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "pick_place_server", [](const rclcpp::Node::SharedPtr& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    auto gripper = moveit_lab::make_group(node, "gripper");
    auto service_node = std::make_shared<rclcpp::Node>("pick_place_service");
    auto service = service_node->create_service<std_srvs::srv::Trigger>("/pick_place",
      [&](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
          std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        try {
          cartesian::home(arm); grasp::fingers(gripper, 0.65);
          for (const auto& target : std::vector<std::vector<double>>{
              {0.3, -0.5, 0.5, -0.2, 0, 0}, {0.3, -0.2, 0.1, 0, 0, 0},
              {-0.3, -0.2, 0.1, 0, 0, 0}, {0, 0, 0, 0, 0, 0}}) {
            moveit_lab::require(arm.setJointValueTarget(target), "Invalid joint goal");
            moveit_lab::execute(arm, "服务关节目标");
          }
          response->success = true; response->message = "Pick and Place succeeded";
        } catch (const std::exception& error) {
          response->success = false; response->message = error.what();
        }
      });
    std::cout << "Pick Place Server ready. Call /pick_place" << std::endl;
    while (moveit_lab::running()) {
      rclcpp::spin_some(service_node);
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
  });
}
