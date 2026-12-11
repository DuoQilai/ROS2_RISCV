#include <moveit_grasp_cpp/grasp.hpp>

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "cartesian_pick_place", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    auto gripper = moveit_lab::make_group(node, "gripper");
    course_scene::Scene scene(node);
    scene.box("table", 0, 0, -0.005, {1, 1.2, 0.01});
    const auto center = node->has_parameter("object_center") ?
      node->get_parameter("object_center").as_double_array() :
      node->declare_parameter("object_center", std::vector<double>{0.38, 0, 0.33});
    const auto size = node->has_parameter("object_size") ?
      node->get_parameter("object_size").as_double_array() :
      node->declare_parameter("object_size", std::vector<double>{0.04, 0.04, 0.04});
    moveit_lab::require(center.size() == 3 && size.size() == 3, "Expected three position and size values");
    // Keep the original vertical distances; move the two columns into the workspace.
    scene.box("target", center[0], center[1], center[2], size);
    scene.allow_gripper_contact("target");
    grasp::fingers(gripper, 0.65);
    cartesian::move(arm, cartesian::pose(center[0], center[1], center[2] - size[2] / 2 + 0.19), "抓取列起点");
    const auto vertical = [&](int count, double increment) {
      const auto start = arm.getCurrentPose().pose;
      std::vector<geometry_msgs::msg::Pose> points;
      for (int i = 0; i < count; ++i) {
        auto point = start; point.position.z += increment * i; points.push_back(point);
      }
      cartesian::follow(arm, points, 0.005);
      moveit_lab::require(rclcpp::sleep_for(std::chrono::seconds(1)) && moveit_lab::running(),
                          "Interrupted while settling");
    };
    vertical(20, -0.01);
    grasp::fingers(gripper, 0); scene.attach("target");
    vertical(15, 0.01);
    cartesian::move(arm, cartesian::pose(0.35, -0.2, 0.45), "放置列起点");
    vertical(18, -0.01);
    scene.detach("target"); grasp::fingers(gripper, 0.65);
    cartesian::home(arm);
  });
}
