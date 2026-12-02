#include <iomanip>
#include <iostream>
#include <Eigen/Geometry>

int main() {
  const Eigen::Quaterniond quaternion = Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitX()) *
      Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(0.1, Eigen::Vector3d::UnitZ());
  const Eigen::Matrix3d rotation = quaternion.toRotationMatrix();
  const Eigen::Vector3d xyz = rotation.eulerAngles(0, 1, 2);
  std::cout << std::setprecision(15)
            << "四元数 [x y z w]: " << quaternion.coeffs().transpose()
            << "\n旋转矩阵:\n" << rotation
            << "\n欧拉角 [z y x]: " << xyz.reverse().transpose() << '\n';
}
