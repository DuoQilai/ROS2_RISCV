#include <moveit_fk_ik_lab_cpp/runner.hpp>

int main(int argc, char **argv)
{
  return moveit_lab::run(argc, argv, "sample_poses", [](const auto &node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    arm.setMaxVelocityScalingFactor(0.7);
    arm.setMaxAccelerationScalingFactor(0.7);
    const std::vector<double> center{0, -0.8, 0.6, -0.3, 0, 0};
    std::string line;
    for (int i=0; i<=18; ++i) {
      if (i) {
        std::cout << "Press Enter for pose " << i << ", q to finish" << std::endl;
        if (!std::getline(std::cin, line) || line == "q") break;
      }
      auto joints = center;
      if (i) {
        const double a = i * 0.37;
        joints[0] += 0.22 * sin(a);
        joints[1] += 0.13 * sin(2*a);
        joints[2] += 0.16 * cos(a);
        joints[3] += 0.33 * cos(2*a);
        joints[4] += 0.38 * sin(2*a);
        joints[5] += 0.35 * cos(3*a);
      }
      moveit_lab::require(arm.setJointValueTarget(joints), "Out of joint limits");
      moveit_lab::execute(arm, "pose " + std::to_string(i) + " executed");
      const auto p = arm.getCurrentPose("gripper_centor_link").pose.position;
      std::cout << "Settled " << i << ": " << p.x << " " << p.y << " " << p.z << std::endl;
    }
  });
}
