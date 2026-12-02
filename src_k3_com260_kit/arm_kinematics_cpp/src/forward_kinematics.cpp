#include <iomanip>
#include <iostream>
#include "arm_kinematics_cpp/kinematics.hpp"

int main(int argc, char **argv) {
  if (argc != 1 && argc != 7) {
    std::cerr << "Usage: forward_kinematics [q1 q2 q3 q4 q5 q6]\n";
    return 2;
  }
  try {
    arm_kinematics::Joints theta = arm_kinematics::Joints::Zero();
    for (int i = 1; i < argc; ++i) theta[i - 1] = std::stod(argv[i]);
    if (!theta.allFinite()) throw std::invalid_argument("joint angles must be finite");
    std::cout << std::setprecision(15) << "末端位姿矩阵:\n"
              << arm_kinematics::forward_kinematics(theta) << '\n';
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 2;
  }
}
