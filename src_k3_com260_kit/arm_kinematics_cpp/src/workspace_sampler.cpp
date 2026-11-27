#include <fstream>
#include <iomanip>
#include <iostream>
#include <random>
#include "arm_kinematics_cpp/kinematics.hpp"

int main(int argc, char **argv) {
  if (argc != 2) {
    std::cerr << "Usage: workspace_sampler OUTPUT.csv\n";
    return 2;
  }
  std::ofstream output(argv[1]);
  if (!output) { std::cerr << "Cannot open output file\n"; return 1; }
  std::mt19937 engine(std::random_device{}());
  output << "x,y,z\n" << std::setprecision(15);
  for (int sample = 0; sample < 5000; ++sample) {
    arm_kinematics::Joints theta;
    for (int joint = 0; joint < 6; ++joint) {
      const double limit = joint % 2 == 0 ? 2.96 : 2.09;
      theta[joint] = std::uniform_real_distribution<double>(-limit, limit)(engine);
    }
    const auto pose = arm_kinematics::forward_kinematics(theta);
    output << pose(0, 3) << ',' << pose(1, 3) << ',' << pose(2, 3) << '\n';
  }
  output.close();
  if (!output) { std::cerr << "Cannot write output file\n"; return 1; }
  std::cout << "5000 samples -> " << argv[1] << '\n';
}
