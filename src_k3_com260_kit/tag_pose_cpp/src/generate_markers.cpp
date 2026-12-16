#include <opencv2/aruco.hpp>
#include <opencv2/imgcodecs.hpp>
#include <iostream>

int main()
{
  auto dict = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_6X6_250);
  for (int id=1; id<=5; ++id) {
    cv::Mat marker;
    dict.generateImageMarker(id, 200, marker);
    auto name = "aruco_" + std::to_string(id) + ".png";
    if (!cv::imwrite(name, marker)) return 1;
    std::cout << name << '\n';
  }
  cv::aruco::GridBoard board({3, 2}, 0.04f, 0.01f, dict);
  cv::Mat image;
  board.generateImage({600, 400}, image);
  if (!cv::imwrite("aruco_board.png", image)) return 1;
  std::cout << "aruco_board.png" << std::endl;
}
