#include <iomanip>
#include <iostream>
#include "arm_kinematics_cpp/kinematics.hpp"

int main(int argc, char **argv) {
  using namespace arm_kinematics;
  if (argc > 2 || (argc == 2 && std::string(argv[1]) != "unreachable")) {
    std::cerr << "Usage: numerical_ik [unreachable]\n";
    return 2;
  }
  Joints known;
  known << 0.2, -0.3, 0.4, -0.2, 0.1, 0.3;
  auto target = forward_kinematics(known);
  if (argc == 2) target(0, 3) = 10.0;
  const Joints initial = known + Joints::Constant(0.01);
  const auto result = numerical_ik(target, initial);
  std::cout << std::setprecision(12) << "目标位姿:\n" << target
            << "\n初值: " << initial.transpose()
            << "\n关节角: " << result.angles.transpose()
            << "\n误差: " << result.error
            << "\nFK 回代矩阵差: " << (forward_kinematics(result.angles) - target).norm()
            << '\n' << (result.converged ? "IK 收敛" : "IK 未收敛") << '\n';
  return result.converged ? 0 : 1;
}
