#include <vector>
#include "moveit_fk_ik_lab_cpp/runner.hpp"

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "move_group_demo", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    moveit_lab::require(arm.setJointValueTarget(std::vector<double>{0.0, 0.5, -0.5, 0.0, 0.0, 0.0}),
                        "Joint goal is outside limits");
    moveit_lab::execute(arm, "joint target [0, 0.5, -0.5, 0, 0, 0]");
  });
}
