#include <iostream>
#include <limits>
#include <open3d/Open3D.h>

int main(int argc, char **argv) {
  if (argc != 3) {
    std::cerr << "Usage: simplify_mesh INPUT.stl OUTPUT.stl\n";
    return 2;
  }
  open3d::geometry::TriangleMesh mesh;
  if (!open3d::io::ReadTriangleMesh(argv[1], mesh) || mesh.triangles_.empty()) {
    std::cerr << "Cannot read a nonempty triangle mesh\n";
    return 1;
  }
  mesh.RemoveDuplicatedVertices();
  mesh.RemoveDuplicatedTriangles();
  mesh.RemoveDegenerateTriangles();
  mesh.RemoveUnreferencedVertices();
  auto simplified = mesh.SimplifyQuadricDecimation(500, std::numeric_limits<double>::infinity(), 1.0);
  if (simplified->triangles_.empty() || simplified->triangles_.size() > 500) {
    std::cerr << "Quadric decimation could not reach the 500-face target for this mesh\n";
    return 1;
  }
  simplified->ComputeTriangleNormals();
  if (!open3d::io::WriteTriangleMesh(argv[2], *simplified)) return 1;
  std::cout << "原始面数: " << mesh.triangles_.size()
            << "\n简化后面数: " << simplified->triangles_.size() << '\n';
  return 0;
}
