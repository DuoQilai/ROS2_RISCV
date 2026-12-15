#include <mutex>
#include <queue>
#include <moveit_grasp_cpp/grasp.hpp>

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "conveyor_belt_grasp", [](const rclcpp::Node::SharedPtr& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    auto gripper = moveit_lab::make_group(node, "gripper");
    std::mutex mutex;
    std::queue<geometry_msgs::msg::Pose> targets;
    auto subscription = node->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/detected_object_pose", 10, [&](const geometry_msgs::msg::PoseStamped& msg) {
        std::lock_guard<std::mutex> guard(mutex); targets.push(msg.pose);
      });
    std::cout << "等待 /detected_object_pose" << std::endl;
    while (moveit_lab::running()) {
      geometry_msgs::msg::Pose target;
      bool ready = false;
      {
        std::lock_guard<std::mutex> guard(mutex);
        if (!targets.empty()) { target = targets.front(); targets.pop(); ready = true; }
      }
      if (!ready) { std::this_thread::sleep_for(std::chrono::milliseconds(50)); continue; }
      auto above = target; above.position.z += 0.12;
      cartesian::move(arm, above, "检测目标预位姿");
      cartesian::move(arm, target, "检测目标抓取位姿");
      grasp::fingers(gripper, 0);
      above.position.z = target.position.z + 0.15;
      cartesian::move(arm, above, "撤离检测目标");
      cartesian::move(arm, cartesian::pose(0.3, -0.2, 0.2), "放置目标");
      grasp::fingers(gripper, 0.65);
      std::cout << "检测目标处理完成" << std::endl;
    }
  });
}
