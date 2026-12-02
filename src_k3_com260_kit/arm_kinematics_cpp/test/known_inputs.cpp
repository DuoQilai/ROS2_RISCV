#include <cassert>
#include <iostream>
#include <random>
#include "arm_kinematics_cpp/kinematics.hpp"

int main() {
  using namespace arm_kinematics;
  const auto zero = forward_kinematics(Joints::Zero());
  assert((zero.block<3, 1>(0, 3) - Eigen::Vector3d(0, -0.068, 0.333)).norm() < 1e-12);
  assert(std::abs(zero.block<3, 3>(0, 0).determinant() - 1) < 1e-12);
  std::mt19937 generator(24);
  std::uniform_real_distribution<double> angles(-1.0, 1.0), perturbation(-0.03, 0.03);
  double worst_error = 0;
  for (int sample = 0; sample < 50; ++sample) {
    Joints known, initial;
    for (int i = 0; i < 6; ++i) {
      known[i] = angles(generator);
      initial[i] = known[i] + perturbation(generator);
    }
    const auto jacobian = compute_jacobian(known);
    assert((jacobian.col(0) - jacobian.col(1)).norm() < 1e-8);
    const auto target = forward_kinematics(known);
    const auto result = numerical_ik(target, initial);
    const double error = (forward_kinematics(result.angles) - target).norm();
    assert(result.converged && error < 2e-4);
    worst_error = std::max(worst_error, error);
  }
  auto unreachable = zero;
  unreachable(0, 3) = 10.0;
  const auto result = numerical_ik(unreachable, Joints::Zero());
  assert(!result.converged && result.angles.allFinite());
  std::cout << "50 reachable targets passed; worst FK matrix error=" << worst_error
            << "; unreachable target rejected\n";
}
