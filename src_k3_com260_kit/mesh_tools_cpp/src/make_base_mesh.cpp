#include <iostream>
#include <open3d/Open3D.h>

int main(int argc, char **argv) {
  if (argc != 2) {
    std::cerr << "Usage: make_base_mesh OUTPUT.stl\n";
    return 2;
  }
  auto mesh = open3d::geometry::TriangleMesh::CreateCylinder(0.08, 0.09, 64, 4);
  mesh->Translate(Eigen::Vector3d(0, 0, 0.045));
  mesh->ComputeTriangleNormals();
  if (!open3d::io::WriteTriangleMesh(argv[1], *mesh)) return 1;
  std::cout << "底座半径 0.08 m，高 0.09 m，面数 " << mesh->triangles_.size() << '\n';
}
