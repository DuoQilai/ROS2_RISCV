# 第19章 实验指导书：相机驱动、标定与视觉检测

## 仿真验证：模拟相机、内参与 TF

### 实验目标

使用 Gazebo 相机核对图像、内参与 TF，确认 COM260 能够读取机器人相机的图像。

### 运行步骤

先完成[图像与相机环境](ch00_common_setup.md#ch30)。每开一个 COM260 终端，加载板端环境；每开一个 x86 终端，定义 `vision`。持续运行的命令各占一个终端。

**COM260**

```bash
source ~/.config/ros2-course-com260-ch30-ch32/env.bash
cd ~/ros2_course_com260_ch30_ch32_deps
```

**x86**

```bash
cd ~/ROS2_RISCV_COM260_CH30_CH32
vision() { bash ~/ROS2_RISCV_COM260_CH30_CH32/course_support/k3_com260_kit/scripts/x86-ch30-ch32.bash exec "$@"; }
```

**x86 终端 1**

```bash
vision ros2 launch robot_sim_demo gazebo2.launch.py gui:=true rviz:=false drive:=false gz_partition:=vision30
```

**COM260 终端 1**

```bash
ros2 run vision_camera_cpp image_viewer --ros-args -r /image_raw:=/camera/image_raw -r /camera_info:=/camera/camera_info
```

**x86 终端 2**

```bash
vision ros2 topic info /camera/image_raw
vision ros2 topic echo --once /camera/camera_info sensor_msgs/msg/CameraInfo
vision ros2 run rqt_image_view rqt_image_view /camera/image_raw
```

**x86 终端 3**

```bash
vision ros2 run tf2_ros tf2_echo base_link camera_link
```

检查图像为 320×180、编码为 `rgb8`，帧名为 `camera_optical_frame`。让 `tf2_echo` 连续输出相机相对底盘的变换。退出时先关观察节点，再在启动 Gazebo 的终端按 Ctrl+C。

![Gazebo 博物馆场景](images/ch30/museum.png)

[Gazebo 博物馆场景动图（GIF）](images/ch30/museum.gif) · [观看视频（MP4）](images/ch30/museum.mp4)

![机器人相机视野](images/ch30/gazebo-camera.png)

[机器人相机视野动图（GIF）](images/ch30/gazebo-camera.gif) · [观看视频（MP4）](images/ch30/gazebo-camera.mp4)

### 观察与验收

检查图像话题类型、图像宽高和内参矩阵。请区分 Gazebo 的 `/camera/image_raw` 与后续 640×480 仿真相机的 `/image_raw`。

> **对应理论章节**：第30章《ROS2图像接口与相机标定》、第31章《颜色检测与YOLO检测》、第32章《AR标签检测与手眼标定》
>
> **实验课时**：6课时

## 实验目标
- 掌握USB相机在ROS2中的驱动方法
- 学会使用cv_bridge进行ROS图像与OpenCV图像转换
- 理解相机内参标定原理和流程
- 能够使用OpenCV进行基本的图像处理
- 掌握OpenCV HSV颜色空间和颜色检测方法
- 学会YOLOv8模型的加载和推理
- 实现ROS2中YOLOv8检测结果的发布
- 掌握AprilTag/ArUco标签的检测和位姿估计方法
- 学会在ROS2中发布标签位姿话题
- 理解手眼标定的原理和流程，能够使用easy_handeye完成眼在手外标定

## 实验环境

- COM260 Kit，ROS 2 Humble，C++17，OpenCV、cv_bridge、image_transport。
- x86 课程容器，Gazebo、usb_cam、camera_calibration、rqt、MoveIt、RViz、easy_handeye2。
- 第 19.2 节使用 YOLOv8n 与 ONNX Runtime，第 19.3 节使用 ArUco、AprilTag 和 xArm 仿真。

## 参考代码说明

| 程序 | 功能 |
|---|---|
| [image_viewer.cpp](../src_k3_com260_kit/vision_camera_cpp/src/image_viewer.cpp) | 读取图像与内参，桌面端用 rqt 显示 |
| [cv_bridge_demo.cpp](../src_k3_com260_kit/vision_camera_cpp/src/cv_bridge_demo.cpp) | 图像双向转换、灰度处理和橙色矩形 |
| [color_detector.cpp](../src_k3_com260_kit/color_detection_cpp/src/color_detector.cpp) | HSV 阈值分割与目标定位 |
| [aruco_detector.cpp](../src_k3_com260_kit/tag_pose_cpp/src/aruco_detector.cpp) | 标签检测与位姿估计 |

先用参考程序观察 `/image_show` 中的橙色矩形，再切到 `/image_processed` 查看灰度图。

**COM260 终端 1**

```bash
ros2 run vision_camera_cpp sim_camera --ros-args -p scene:=shapes
```

**COM260 终端 2**

```bash
ros2 run vision_camera_cpp cv_bridge_demo
```

**x86 终端 1**

```bash
vision ros2 run rqt_image_view rqt_image_view /image_show
```

![橙色矩形与图像转换](images/ch30/bridge.png)

[橙色矩形与图像转换动图（GIF）](images/ch30/bridge.gif) · [观看视频（MP4）](images/ch30/bridge.mp4)

每次换场景，先在原相机终端按 Ctrl+C，再停止处理和显示程序。每个练习包只创建一次。下文从参考包复制源文件后，逐个对照相应代码，修改后重新构建。首次编译成功后，在运行练习包的新 COM260 终端中先完成本节开头的环境准备，再执行：

```bash
source ~/ros2_arm_com260_vision_ws/install/setup.bash
cd ~/ros2_course_com260_ch30_ch32_deps
```

## 19.1 相机驱动与标定

本节先检查相机接口，再依次完成图像处理、标定、校正和数据回放。

### 19.1.1 安装依赖

在 x86 终端检查容器中预装的依赖。

```bash
vision ros2 pkg prefix usb_cam
vision ros2 pkg prefix camera_calibration
vision ros2 pkg prefix rqt_image_view
```

### 19.1.2 检测摄像头设备

在 x86 宿主机查看视频设备。仿真使用 ROS 图像话题，无需视频设备文件。

```bash
ls /dev/video* 2>/dev/null || echo "使用仿真图像源"
if command -v v4l2-ctl >/dev/null; then v4l2-ctl --list-devices; fi
```

### 19.1.3 启动usb_cam节点

仿真使用 `sim_camera` 提供同名的图像和内参话题。`usb_cam` 是 USB 视频设备的驱动，查看驱动入口后，在 COM260 上启动仿真相机。

**x86 终端 1**

```bash
vision ros2 pkg executables usb_cam
```

**COM260 终端 1**

```bash
ros2 run vision_camera_cpp sim_camera --ros-args -p scene:=shapes
```

使用 USB 驱动时，在可访问摄像头的 ROS 2 主机上运行 `ros2 run usb_cam usb_cam_node_exe`，同一时间只启用一个图像源。

### 19.1.4 验证图像流

**x86 终端 1**

```bash
vision ros2 topic list
vision ros2 topic info /image_raw
vision ros2 topic type /image_raw
vision ros2 topic echo --once /camera_info sensor_msgs/msg/CameraInfo
vision ros2 run rqt_image_view rqt_image_view /image_raw
```

应能看到移动的圆形、矩形、正方形和三角形。关闭相机与观察窗口。

### 19.1.5 创建实验功能包

在 COM260 终端创建 `ch19_camera`。保留 `camera.hpp` 中共用的消息类型和内参定义。

```bash
source ~/.config/ros2-course-com260-ch30-ch32/env.bash
repo=~/ROS2_RISCV_COM260_CH30_CH32/src_k3_com260_kit
ws=~/ros2_arm_com260_vision_ws
mkdir -p "$ws/src"
cd "$ws/src"
ros2 pkg create --build-type ament_cmake ch19_camera
cp "$repo/vision_camera_cpp"/src/* ch19_camera/src/
```

### 19.1.6 编写图像订阅和显示节点

打开 `~/ros2_arm_com260_vision_ws/src/ch19_camera/src/image_viewer.cpp`。在 COM260 上打印图像信息，通过 x86 的图像窗口观察画面。

```cpp
#include "camera.hpp"
#include <opencv2/highgui.hpp>

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("image_viewer");
  const bool display = node->declare_parameter("display", false);
  auto info = node->create_subscription<CameraInfo>("/camera_info", 10,
    [&](CameraInfo::ConstSharedPtr m) {
      RCLCPP_INFO_ONCE(node->get_logger(), "K: fx=%.2f fy=%.2f cx=%.2f cy=%.2f",
                       m->k[0], m->k[4], m->k[2], m->k[5]);
    });
  auto sub = node->create_subscription<Image>("/image_raw", 10, [&](Image::ConstSharedPtr msg) {
    auto frame = cv_bridge::toCvShare(msg, "bgr8");
    RCLCPP_INFO_THROTTLE(node->get_logger(), *node->get_clock(), 1000,
      "%ux%u %s frame=%s", msg->width, msg->height, msg->encoding.c_str(), msg->header.frame_id.c_str());
    if (display) {
      cv::imshow("Image", frame->image);
      if (cv::waitKey(1) == 27) rclcpp::shutdown();
    }
  });
  rclcpp::spin(node);
  if (display) cv::destroyAllWindows();
  if (rclcpp::ok()) rclcpp::shutdown();
}
```

### 19.1.7 编写图像处理节点 (灰度+边缘检测)

打开 `~/ros2_arm_com260_vision_ws/src/ch19_camera/src/image_processor.cpp`。先转为灰度，再用 50、150 两个阈值进行 Canny 边缘检测。

```cpp
#include "camera.hpp"

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("image_processor");
  auto gray_pub = node->create_publisher<Image>("/image_gray", 10);
  auto edge_pub = node->create_publisher<Image>("/image_edges", 10);
  auto sub = node->create_subscription<Image>("/image_raw", 10, [&](Image::ConstSharedPtr msg) {
    auto frame = cv_bridge::toCvShare(msg, "bgr8");
    cv::Mat gray, edges;
    cv::cvtColor(frame->image, gray, cv::COLOR_BGR2GRAY);
    cv::Canny(gray, edges, 50, 150);
    gray_pub->publish(*cv_bridge::CvImage(msg->header, "mono8", gray).toImageMsg());
    edge_pub->publish(*cv_bridge::CvImage(msg->header, "mono8", edges).toImageMsg());
    RCLCPP_INFO_THROTTLE(node->get_logger(), *node->get_clock(), 1000,
      "gray=%.1f edge pixels=%d", cv::mean(gray)[0], cv::countNonZero(edges));
  });
  rclcpp::spin(node);
  rclcpp::shutdown();
}
```

### 19.1.8 编写相机信息发布器

打开 `~/ros2_arm_com260_vision_ws/src/ch19_camera/src/camera_info_publisher.cpp`。以 1 Hz 发布内参。程序只在相机没有发布内参时使用。

```cpp
#include "camera.hpp"

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("camera_info_publisher");
  auto pub = node->create_publisher<CameraInfo>("/camera_info", 10);
  auto info = intrinsics();
  auto timer = node->create_wall_timer(std::chrono::seconds(1), [&] {
    info.header.stamp = node->now();
    pub->publish(info);
  });
  rclcpp::spin(node);
  rclcpp::shutdown();
}
```

```cpp
#pragma once
#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>

using Image = sensor_msgs::msg::Image;
using CameraInfo = sensor_msgs::msg::CameraInfo;

inline CameraInfo intrinsics()
{
  CameraInfo info;
  info.header.frame_id = "camera_link";
  info.width = 640;
  info.height = 480;
  info.distortion_model = "plumb_bob";
  info.d.assign(5, 0.);
  info.k = {530, 0, 320, 0, 530, 240, 0, 0, 1};
  info.r = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  info.p = {530, 0, 320, 0, 0, 530, 240, 0, 0, 0, 1, 0};
  return info;
}
```

### 19.1.9 相机标定

棋盘格有 9×7 个方格、8×6 个内部角点，格边长为 24.5 mm。仿真相机循环改变棋盘位置、距离和倾角。标定参数 `--size` 填内部角点数。

**COM260 终端 1**

```bash
ros2 run vision_camera_cpp sim_camera --ros-args -p scene:=board
```

**x86 终端 1**

```bash
vision ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.0245 image:=/image_raw camera:=/camera
```

### 19.1.10 标定操作步骤

仿真会自动移动标定板。观察以下动作，并在 x86 窗口中完成计算和保存。

1. 将标定板放在摄像头视野内
2. 缓慢移动标定板: 上下、左右、前后、倾斜旋转
3. 观察右侧进度条:
   - X: 左右移动
   - Y: 上下移动
   - Size: 前后移动
   - Skew: 倾斜角度
4. 每个进度条变绿后, 点击CALIBRATE
5. 等待计算完成, 查看标定结果
6. 点击SAVE保存标定参数
7. 点击 COMMIT 将参数写入相机，观察 `/camera_info` 的更新

![棋盘格采集与标定](images/ch30/calibration.png)

[棋盘格采集与标定动图（GIF）](images/ch30/calibration.gif) · [观看视频（MP4）](images/ch30/calibration.mp4)

### 19.1.11 查看标定结果

先解压参数文件，再把内参矩阵与相机发布的 `k` 对照。请在停止容器前解压。

**x86 宿主机终端**

```bash
vision bash -c 'mkdir -p /data/calib_result && tar -xzf /tmp/calibrationdata.tar.gz -C /data/calib_result'
cat ~/ros2_course_com260_ch30_ch32_humble_ws/calib_result/ost.yaml
vision ros2 topic echo --once /camera_info sensor_msgs/msg/CameraInfo --field k
```

**能连接两端的电脑**

```bash
scp -3 duomaomao:ros2_course_com260_ch30_ch32_humble_ws/calib_result/ost.yaml com260:ros2_course_com260_ch30_ch32_deps/ost.yaml
```

记下 `fx`、`fy`、`cx`、`cy` 和畸变系数，再停止棋盘格相机。

### 19.1.12 使用标定结果矫正图像

打开 `~/ros2_arm_com260_vision_ws/src/ch19_camera/src/undistort.cpp`。选择 YAML 文件或从 CameraInfo 读入内参，调用 `cv::undistort`。

```cpp
#include "camera.hpp"
#include <opencv2/calib3d.hpp>
#include <yaml-cpp/yaml.h>

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("undistort");
  cv::Mat k, d;
  const auto path = node->declare_parameter<std::string>("calibration_file", "");
  if (!path.empty()) {
    auto data = YAML::LoadFile(path);
    k = cv::Mat(data["camera_matrix"]["data"].as<std::vector<double>>(), true).reshape(1, 3);
    d = cv::Mat(data["distortion_coefficients"]["data"].as<std::vector<double>>(), true);
  }
  auto info = node->create_subscription<CameraInfo>("/camera_info", 10, [&](CameraInfo::ConstSharedPtr m) {
    if (path.empty() && m->k[0] > 0) {
      k = cv::Mat(m->k, true).reshape(1, 3);
      d = cv::Mat(m->d, true);
    }
  });
  auto pub = node->create_publisher<Image>("/image_undistorted", 10);
  auto compare = node->create_publisher<Image>("/undistort_comparison", 10);
  auto sub = node->create_subscription<Image>("/image_raw", 10, [&](Image::ConstSharedPtr msg) {
    if (k.empty()) return;
    auto frame = cv_bridge::toCvShare(msg, "bgr8");
    cv::Mat fixed, pair;
    cv::undistort(frame->image, fixed, k, d);
    pub->publish(*cv_bridge::CvImage(msg->header, "bgr8", fixed).toImageMsg());
    cv::hconcat(frame->image, fixed, pair);
    compare->publish(*cv_bridge::CvImage(msg->header, "bgr8", pair).toImageMsg());
    RCLCPP_INFO_THROTTLE(node->get_logger(), *node->get_clock(), 1000,
      "fx=%.2f k1=%.5f mean change=%.2f", k.at<double>(0,0), d.empty() ? 0 : d.at<double>(0),
      cv::norm(frame->image, fixed, cv::NORM_L1) / (3 * fixed.total()));
  });
  rclcpp::spin(node);
  rclcpp::shutdown();
}
```

### 19.1.13 配置CMakeLists.txt并编译运行

在 COM260 终端按练习包名配置构建文件。

```bash
source ~/.config/ros2-course-com260-ch30-ch32/env.bash
repo=~/ROS2_RISCV_COM260_CH30_CH32/src_k3_com260_kit
ws=~/ros2_arm_com260_vision_ws
cd "$ws/src"
for file in CMakeLists.txt package.xml; do
  sed 's/vision_camera_cpp/ch19_camera/g' "$repo/vision_camera_cpp/$file" > "ch19_camera/$file"
done
cd "$ws"
CMAKE_BUILD_PARALLEL_LEVEL=3 MAKEFLAGS=-j3 python3 -m colcon build \
  --packages-select ch19_camera --executor sequential --symlink-install \
  --cmake-args -DVISION_DEPS="$HOME/ros2_course_com260_ch30_ch32_deps/root"
source ~/ros2_arm_com260_vision_ws/install/setup.bash
cd ~/ros2_course_com260_ch30_ch32_deps
```

单独启动内参发布器，确认矩阵后停止该节点。

**COM260 终端 1**

```bash
ros2 run ch19_camera camera_info_publisher
```

**x86 终端 1**

```bash
vision ros2 topic echo --once /camera_info sensor_msgs/msg/CameraInfo --field k
```

**COM260 终端 1**

```bash
ros2 run vision_camera_cpp sim_camera --ros-args -p scene:=shapes
```

**COM260 终端 2**

```bash
ros2 run ch19_camera image_viewer
```

**COM260 终端 3**

```bash
ros2 run ch19_camera image_processor
```

**x86 终端 1**

```bash
vision ros2 run rqt_image_view rqt_image_view /image_gray
```

![灰度图像](images/ch30/gray.png)

[灰度图像动图（GIF）](images/ch30/gray.gif) · [观看视频（MP4）](images/ch30/gray.mp4)

切换到 `/image_edges` 查看轮廓。

![Canny 边缘](images/ch30/edges.png)

[Canny 边缘动图（GIF）](images/ch30/edges.gif) · [观看视频（MP4）](images/ch30/edges.mp4)

结束这组节点后启动校正，左右比较原图和校正图。

**COM260 终端 1**

```bash
ros2 run vision_camera_cpp sim_camera --ros-args -p scene:=board
```

**COM260 终端 2**

```bash
ros2 run ch19_camera undistort --ros-args -p calibration_file:=ost.yaml
```

**x86 终端 1**

```bash
vision ros2 run rqt_image_view rqt_image_view /undistort_comparison
```

![原图与去畸变结果](images/ch30/comparison.png)

[原图与去畸变结果动图（GIF）](images/ch30/comparison.gif) · [观看视频（MP4）](images/ch30/comparison.mp4)

### 19.1.14 录制和回放图像数据

关闭棋盘格和校正程序。另起图形场景，录制数秒后在终端 2 按 Ctrl+C，再停止终端 1 的相机。

**COM260 终端 1**

```bash
ros2 run vision_camera_cpp sim_camera --ros-args -p scene:=shapes
```

**COM260 终端 2**

```bash
bag="camera_$(date +%Y%m%d_%H%M%S)"
ros2 bag record /image_raw /camera_info -o "$bag"
```

**COM260 终端 2，沿用上面的 bag 变量**

```bash
ros2 bag info "$bag"
ros2 bag play "$bag" --loop
```

**x86 终端 1**

```bash
vision ros2 run rqt_image_view rqt_image_view /image_raw
```

确认图像在回放时继续变化，按 Ctrl+C 停止回放。

![相机数据回放](../lab_manuals_k3_com260_kit/images/ch30/replay.png)

[相机数据回放动图（GIF）](../lab_manuals_k3_com260_kit/images/ch30/replay.gif) · [观看视频（MP4）](../lab_manuals_k3_com260_kit/images/ch30/replay.mp4)

## 19.2 颜色检测与 YOLO 检测

图像源改为 `objects` 时，仿真相机在画面中移动示例照片。绿色边框用于定位感兴趣区域。

### 19.2.1 安装依赖

按[第 31 章环境](ch00_common_setup.md#ch31)安装导出工具并构建板端依赖。模型下载与转换在 19.2.4 完成。

**COM260**

```bash
ros2 interface show vision_msgs/msg/Detection2DArray
```

**x86 宿主机**

```bash
~/ros2_course_com260_ch30_ch32_deps/export/bin/python -c "import ultralytics, onnx; print(ultralytics.__version__)"
```

### 19.2.2 创建实验包

```bash
source ~/.config/ros2-course-com260-ch30-ch32/env.bash
repo=~/ROS2_RISCV_COM260_CH30_CH32/src_k3_com260_kit
ws=~/ros2_arm_com260_vision_ws
cd "$ws/src"
ros2 pkg create --build-type ament_cmake ch19_detection
cp "$repo"/{color_detection_cpp,yolo_detection_cpp}/src/* ch19_detection/src/
```

### 19.2.3 编写HSV颜色检测节点

打开 `~/ros2_arm_com260_vision_ws/src/ch19_detection/src/color_detector.cpp`。先将 BGR 转为 HSV，再按参数提取区域。比较掩膜和最小外接矩形。

```cpp
#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

using Image = sensor_msgs::msg::Image;

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("color_detector");
  auto result = node->create_publisher<Image>("/detection/color_result", 10);
  auto preview = node->create_publisher<Image>("/color_preview", 1);
  auto mask_pub = node->create_publisher<Image>("/color_mask", 10);
  auto info = node->create_publisher<std_msgs::msg::String>("/detection/color_info", 10);
  node->declare_parameter("h_min", 35);
  node->declare_parameter("h_max", 85);
  node->declare_parameter("s_min", 50);
  node->declare_parameter("s_max", 255);
  node->declare_parameter("v_min", 50);
  node->declare_parameter("v_max", 255);
  auto value = [&](const char *name) { return double(node->get_parameter(name).as_int()); };
  const auto kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, {5,5});
  auto sub = node->create_subscription<Image>("/image_raw", 10, [&](Image::ConstSharedPtr msg) {
    auto frame = cv_bridge::toCvCopy(msg, "bgr8");
    cv::Mat hsv, mask;
    cv::cvtColor(frame->image, hsv, cv::COLOR_BGR2HSV);
    cv::inRange(hsv, cv::Scalar(value("h_min"), value("s_min"), value("v_min")),
                     cv::Scalar(value("h_max"), value("s_max"), value("v_max")), mask);
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);
    if (preview->get_subscription_count()) {
      cv::Mat binary, filtered, strip;
      cv::cvtColor(mask, binary, cv::COLOR_GRAY2BGR);
      cv::bitwise_and(frame->image, frame->image, filtered, mask);
      cv::hconcat(std::vector<cv::Mat>{frame->image, binary, filtered}, strip);
      cv::resize(strip, strip, {}, 0.5, 0.5, cv::INTER_AREA);
      preview->publish(*cv_bridge::CvImage(msg->header, "bgr8", strip).toImageMsg());
    }
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    std::ostringstream objects;
    int count = 0;
    for (const auto &c : contours) {
      const auto area = cv::contourArea(c);
      if (area < 500) continue;
      const auto box = cv::minAreaRect(c);
      cv::Point2f pts[4];
      box.points(pts);
      for (int i=0; i<4; ++i) cv::line(frame->image, pts[i], pts[(i+1)%4], {0,120,0}, 2);
      cv::circle(frame->image, box.center, 5, {0,0,255}, -1);
      objects << " center=" << box.center << " size=" << box.size
              << " angle=" << box.angle << " area=" << area;
      ++count;
    }
    std_msgs::msg::String text;
    text.data = "Detected " + std::to_string(count) + " objects";
    cv::putText(frame->image, text.data, {10,30}, 0, 0.7, {0,110,0}, 2);
    text.data += objects.str();
    info->publish(text);
    mask_pub->publish(*cv_bridge::CvImage(msg->header, "mono8", mask).toImageMsg());
    result->publish(*frame->toImageMsg());
    RCLCPP_INFO_THROTTLE(node->get_logger(), *node->get_clock(), 1000, "%s", text.data.c_str());
  });
  rclcpp::spin(node);
  rclcpp::shutdown();
}
```

### 19.2.4 下载YOLOv8模型

在 x86 宿主机导出 YOLOv8n 的 COCO 权重。输入为 640×640，输出形状为 `[1,84,8400]`。

```bash
cd ~/ros2_course_com260_ch30_ch32_deps
curl -fL --retry 3 https://github.com/ultralytics/assets/releases/download/v8.3.0/yolov8n.pt -o yolov8n.pt
echo 'f59b3d833e2ff32e194b5bb8e08d211dc7c5bdf144b90d2c8412c47ccfc83b36  yolov8n.pt' | sha256sum -c -
export/bin/python -c 'from ultralytics import YOLO; YOLO("yolov8n.pt").export(format="onnx", imgsz=640, simplify=True, opset=12)'
```

在能 SSH 到两端的电脑上复制模型和 Ultralytics 示例照片。`com260` 和 `duomaomao` 分别是板端和 x86 的 SSH 别名。

```bash
curl -fL https://raw.githubusercontent.com/ultralytics/ultralytics/main/ultralytics/assets/bus.jpg -o bus.jpg
scp bus.jpg com260:ros2_course_com260_ch30_ch32_deps/
scp -3 duomaomao:ros2_course_com260_ch30_ch32_deps/yolov8n.onnx com260:ros2_course_com260_ch30_ch32_deps/
```

### 19.2.5 编写YOLOv8检测节点

打开 `~/ros2_arm_com260_vision_ws/src/ch19_detection/src/yolo_detector.cpp`。模型类见下一步。读取 COCO 类别分数，筛选候选框并执行非极大值抑制。

```cpp
#include "model.hpp"
#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>

using Image = sensor_msgs::msg::Image;
using Detections = vision_msgs::msg::Detection2DArray;

cv::Rect green_region(const cv::Mat &image)
{
  cv::Mat hsv, mask;
  cv::cvtColor(image, hsv, cv::COLOR_BGR2HSV);
  cv::inRange(hsv, cv::Scalar(35,50,50), cv::Scalar(85,255,255), mask);
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
  cv::Rect best;
  for (const auto &c : contours)
    if (cv::contourArea(c) > std::max(500, best.area())) best = cv::boundingRect(c);
  return best;
}

void detect(Model &model, cv::Mat &image, cv::Rect roi, float threshold, Detections &msg)
{
  if (roi.empty()) return;
  auto rows = model.predict(image(roi));
  std::vector<cv::Rect> boxes;
  std::vector<float> scores;
  std::vector<int> classes, keep;
  for (int i = 0; i < rows.rows; ++i) {
    auto p = rows.ptr<float>(i);
    auto score = std::max_element(p+4, p+84);
    if (*score < threshold) continue;
    const float sx = roi.width/640.f, sy = roi.height/640.f;
    cv::Rect box(roi.x + cvRound((p[0]-p[2]/2)*sx), roi.y + cvRound((p[1]-p[3]/2)*sy),
                 cvRound(p[2]*sx), cvRound(p[3]*sy));
    boxes.push_back(box & roi);
    scores.push_back(*score);
    classes.push_back(score - (p+4));
  }
  cv::dnn::NMSBoxesBatched(boxes, scores, classes, threshold, 0.45, keep);
  for (int i : keep) {
    auto &d = msg.detections.emplace_back();
    d.header = msg.header;
    auto &hyp = d.results.emplace_back().hypothesis;
    hyp.class_id = std::to_string(classes[i]);
    hyp.score = scores[i];
    const auto b = boxes[i];
    d.bbox.center.position.x = b.x + b.width/2.;
    d.bbox.center.position.y = b.y + b.height/2.;
    d.bbox.size_x = b.width;
    d.bbox.size_y = b.height;
    cv::rectangle(image, b, {0,190,255}, 2);
    cv::putText(image, cv::format("COCO %d %.2f", classes[i], scores[i]),
                b.tl()+cv::Point(0,16), 0, 0.5, {20,20,255}, 2);
  }
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("yolo_detector");
  const auto path = node->declare_parameter<std::string>("model_path", "yolov8n.onnx");
  const auto threshold = node->declare_parameter("conf_threshold", 0.5);
  const bool fusion = node->declare_parameter("fusion", false);
  Model model(path, node->declare_parameter("use_onnxruntime", false));
  auto pub = node->create_publisher<Detections>("/yolo/detections", 10);
  auto view = node->create_publisher<Image>("/yolo/annotated", 10);
  auto sub = node->create_subscription<Image>("/image_raw", 1, [&](Image::ConstSharedPtr input) {
    auto frame = cv_bridge::toCvCopy(input, "bgr8");
    auto &image = frame->image;
    auto roi = fusion ? green_region(image) : cv::Rect(0,0,image.cols,image.rows);
    Detections msg;
    msg.header = input->header;
    const auto start = std::chrono::steady_clock::now();
    detect(model, image, roi, threshold, msg);
    double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
    RCLCPP_INFO(node->get_logger(), "ROI %d,%d %dx%d detections=%zu time=%.3fs",
                roi.x, roi.y, roi.width, roi.height, msg.detections.size(), seconds);
    pub->publish(msg);
    view->publish(*frame->toImageMsg());
  });
  rclcpp::spin(node);
  rclcpp::shutdown();
}
```

### 19.2.6 编写ONNX推理节点(备选)

打开 `~/ros2_arm_com260_vision_ws/src/ch19_detection/src/model.hpp`。两种推理后端复用检测节点。默认用 OpenCV DNN，设置 `use_onnxruntime:=true` 时调用原生 ONNX Runtime。

```cpp
#pragma once
#include <onnxruntime_cxx_api.h>
#include <opencv2/dnn.hpp>

class Model {
  cv::dnn::Net net;
  Ort::Env env{ORT_LOGGING_LEVEL_WARNING, "yolo"};
  Ort::Session session{nullptr};

public:
  Model(const std::string &path, bool use_ort)
  {
    if (use_ort) {
      Ort::SessionOptions opts;
      opts.SetIntraOpNumThreads(4);
      session = Ort::Session(env, path.c_str(), opts);
    } else {
      net = cv::dnn::readNetFromONNX(path);
    }
  }

  cv::Mat predict(const cv::Mat &image)
  {
    auto blob = cv::dnn::blobFromImage(image, 1./255, {640,640}, {}, true);
    if (!net.empty()) {
      net.setInput(blob);
      cv::Mat output = net.forward();
      CV_Assert(output.total() == 84*8400);
      return output.reshape(1, 84).t();
    }
    const int64_t dims[] = {1, 3, 640, 640};
    auto mem = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    auto tensor = Ort::Value::CreateTensor<float>(mem, blob.ptr<float>(), blob.total(), dims, 4);
    const char *input = "images", *output = "output0";
    auto result = session.Run(Ort::RunOptions{nullptr}, &input, &tensor, 1, &output, 1);
    CV_Assert(result[0].GetTensorTypeAndShapeInfo().GetShape() == std::vector<int64_t>({1,84,8400}));
    return cv::Mat(84, 8400, CV_32F, result[0].GetTensorMutableData<float>()).t();
  }
};
```

### 19.2.7 编写颜色+形状联合检测

打开 `~/ros2_arm_com260_vision_ws/src/ch19_detection/src/color_shape_detector.cpp`。用轮廓近似的顶点数和长宽比区分三角形、圆形、正方形和矩形。

```cpp
#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>

using Image = sensor_msgs::msg::Image;

std::string shape(const std::vector<cv::Point> &c)
{
  std::vector<cv::Point> vertices;
  cv::approxPolyDP(c, vertices, 0.04 * cv::arcLength(c, true), true);
  if (vertices.size() == 3) return "triangle";
  if (vertices.size() == 4) {
    auto box = cv::boundingRect(c);
    double aspect = double(box.width)/box.height;
    return 0.9 < aspect && aspect < 1.1 ? "square" : "rectangle";
  }
  return vertices.size() > 6 ? "circle" : "polygon";
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("color_shape_detector");
  bool multi = node->declare_parameter("multi_color", false);
  struct Range { std::string name; int low, high; cv::Scalar color; };
  std::vector<Range> ranges{{"red",0,10,{0,0,255}}, {"blue",100,multi?124:130,{255,0,0}},
    {"green",35,multi?77:85,{0,160,0}}, {"yellow",multi?26:20,multi?34:35,{0,165,190}}};
  if (multi) ranges.push_back({"orange",11,25,{0,110,255}});
  auto pub = node->create_publisher<Image>("/detection/color_shape", 10);
  auto sub = node->create_subscription<Image>("/image_raw", 10, [&](Image::ConstSharedPtr msg) {
    auto frame = cv_bridge::toCvCopy(msg, "bgr8");
    cv::Mat hsv, mask;
    cv::cvtColor(frame->image, hsv, cv::COLOR_BGR2HSV);
    std::string found;
    const int s = multi ? 43 : 50, v = multi ? 46 : 50;
    for (const auto &r : ranges) {
      cv::inRange(hsv, cv::Scalar(r.low,s,v), cv::Scalar(r.high,255,255), mask);
      if (r.name == "red") {
        cv::Mat red;
        cv::inRange(hsv, cv::Scalar(multi?156:170,s,v), cv::Scalar(180,255,255), red);
        mask |= red;
      }
      auto kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, {3,3});
      cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);
      cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);
      std::vector<std::vector<cv::Point>> contours;
      cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
      for (const auto &c : contours) {
        if (cv::contourArea(c) < 1000) continue;
        auto box = cv::boundingRect(c);
        auto label = r.name + " " + shape(c);
        found += label + " ";
        cv::rectangle(frame->image, box, r.color, 2);
        cv::putText(frame->image, label, box.tl()-cv::Point(0,8), 0, 0.65, r.color, 2);
      }
    }
    pub->publish(*frame->toImageMsg());
    RCLCPP_INFO_THROTTLE(node->get_logger(), *node->get_clock(), 1000, "%s", found.c_str());
  });
  rclcpp::spin(node);
  rclcpp::shutdown();
}
```

### 19.2.8 配置CMakeLists.txt并编译运行

将两个参考包的目标合并到同一个 `ch19_detection` 练习包中。

```bash
source ~/.config/ros2-course-com260-ch30-ch32/env.bash
repo=~/ROS2_RISCV_COM260_CH30_CH32/src_k3_com260_kit
ws=~/ros2_arm_com260_vision_ws
cd "$ws/src"
sed 's/yolo_detection_cpp/ch19_detection/g; s/set(nodes /set(nodes color_detector color_shape_detector /; /find_package(vision_msgs REQUIRED)/a find_package(std_msgs REQUIRED)
s/rclcpp sensor_msgs vision_msgs/rclcpp sensor_msgs std_msgs vision_msgs/' "$repo/yolo_detection_cpp/CMakeLists.txt" > ch19_detection/CMakeLists.txt
sed 's/yolo_detection_cpp/ch19_detection/g; /<depend>vision_msgs/a\  <depend>std_msgs</depend>' "$repo/yolo_detection_cpp/package.xml" > ch19_detection/package.xml
cd "$ws"
CMAKE_BUILD_PARALLEL_LEVEL=3 MAKEFLAGS=-j3 python3 -m colcon build \
  --packages-select ch19_detection --executor sequential --symlink-install \
  --cmake-args -DVISION_DEPS="$HOME/ros2_course_com260_ch30_ch32_deps/root"
source ~/ros2_arm_com260_vision_ws/install/setup.bash
cd ~/ros2_course_com260_ch30_ch32_deps
```

**COM260 终端 1**

```bash
ros2 run vision_camera_cpp sim_camera --ros-args -p scene:=shapes
```

**COM260 终端 2**

```bash
ros2 run ch19_detection color_detector
```

**x86 终端 1**

```bash
vision ros2 run rqt_image_view rqt_image_view /detection/color_result
```

![绿色目标](images/ch31/green.png)

[绿色目标动图（GIF）](images/ch31/green.gif) · [观看视频（MP4）](images/ch31/green.mp4)

在终端 2 停止颜色检测，依次执行下面的命令。先观察蓝色目标，再改为形状分类，显示窗口选择 `/detection/color_shape`。

```bash
ros2 run ch19_detection color_detector --ros-args -p h_min:=100 -p h_max:=124
# 观察后按 Ctrl+C，再执行下一条
ros2 run ch19_detection color_shape_detector
```

![调整色调后的蓝色目标](images/ch31/blue.png)

[调整色调后的蓝色目标动图（GIF）](images/ch31/blue.gif) · [观看视频（MP4）](images/ch31/blue.mp4)

![颜色与形状分类](images/ch31/shape.png)

[颜色与形状分类动图（GIF）](images/ch31/shape.gif) · [观看视频（MP4）](images/ch31/shape.mp4)

结束上一组节点。用全图推理后，在 COM260 终端 2 按 Ctrl+C 换用备选后端。观察检测框、类别号和置信度。ONNX Runtime 若在启动时输出 `already registered`，等待加载完成后检查 `detections` 和 `/yolo/detections`。

**COM260 终端 1**

```bash
ros2 run vision_camera_cpp sim_camera --ros-args -p scene:=objects
```

**COM260 终端 2**

```bash
ros2 run ch19_detection yolo_detector
```

**x86 终端 1**

```bash
vision ros2 run rqt_image_view rqt_image_view /yolo/annotated
```

![YOLOv8n 目标框](images/ch31/yolo.png)

[YOLOv8n 目标框动图（GIF）](images/ch31/yolo.gif) · [观看视频（MP4）](images/ch31/yolo.mp4)

**COM260 终端 2**

```bash
ros2 run ch19_detection yolo_detector --ros-args -p use_onnxruntime:=true
```

**COM260 终端 3**

```bash
ros2 topic echo --once /yolo/detections vision_msgs/msg/Detection2DArray
```

![ONNX Runtime 推理](images/ch31/yolo-ort.png)

[ONNX Runtime 推理动图（GIF）](images/ch31/yolo-ort.gif) · [观看视频（MP4）](images/ch31/yolo-ort.mp4)

### 19.2.9 使用rqt_reconfigure调试参数

停止照片场景与检测节点，回到图形场景。

**COM260 终端 1**

```bash
ros2 run vision_camera_cpp sim_camera --ros-args -p scene:=shapes
```

**COM260 终端 2**

```bash
ros2 run ch19_detection color_detector
```

**x86 终端 1**

```bash
vision ros2 run rqt_image_view rqt_image_view /detection/color_result
```

**x86 终端 2**

```bash
vision ros2 run rqt_reconfigure rqt_reconfigure
```

在参数面板选择 `color_detector`，把 `h_max` 提高到 124，再把 `h_min` 提高到 100。也可以在 COM260 新终端用以下命令调整。

```bash
ros2 param set /color_detector h_max 124
ros2 param set /color_detector h_min 100
```

先点击关闭按钮退出参数面板，再停止颜色检测。在 COM260 终端 2 改用表中的绿色阈值，图像窗口选择 `/color_mask` 检查分割边界。

```bash
ros2 run ch19_detection color_detector --ros-args -p h_max:=77 -p s_min:=43 -p v_min:=46
```

![绿色区域掩膜](images/ch31/mask.png)

[绿色区域掩膜动图（GIF）](images/ch31/mask.gif) · [观看视频（MP4）](images/ch31/mask.mp4)

## 19.3 AR 标签检测与手眼标定

确定标签字典和边长后，先验证标签相对相机的位姿，再求解固定相机相对基座的变换。

### 19.3.1 安装依赖

完成[第 32 章配置](ch00_common_setup.md#ch32)。

**COM260**

```bash
pkg-config --modversion opencv4
```

**x86**

```bash
vision ros2 pkg prefix easy_handeye2
```

### 19.3.2 生成ArUco标签

在 COM260 当前目录生成 5 个单独标签，观察前 4 个编号。程序同时生成组合标定板 `aruco_board.png`。

```bash
ros2 run tag_pose_cpp generate_markers
ls aruco_*.png
```

```cpp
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
```

### 19.3.3 创建实验包

```bash
source ~/.config/ros2-course-com260-ch30-ch32/env.bash
repo=~/ROS2_RISCV_COM260_CH30_CH32/src_k3_com260_kit
ws=~/ros2_arm_com260_vision_ws
mkdir -p "$ws/src"
cd "$ws/src"
ros2 pkg create --build-type ament_cmake ch19_aruco
cp "$repo/tag_pose_cpp"/src/* ch19_aruco/src/
```

### 19.3.4 编写ArUco检测节点

打开 `~/ros2_arm_com260_vision_ws/src/ch19_aruco/src/aruco_detector.cpp`。编号 1、2 对应边长 65 mm，3、4 对应 40 mm。话题名的每一段须以非数字开头，故编号 1 的话题为 `/aruco/id_1/pose`，坐标系为 `aruco_1`。

```cpp
#include <cv_bridge/cv_bridge.h>
#include <opencv2/aruco.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/transform_broadcaster.h>

using Pose = geometry_msgs::msg::PoseStamped;
using Info = sensor_msgs::msg::CameraInfo;
using Image = sensor_msgs::msg::Image;

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("aruco_detector");
  const auto size = node->declare_parameter("marker_size", 0.065);
  const bool multi = node->declare_parameter("multi_size", false);
  auto dict = node->declare_parameter<std::string>("dictionary", "DICT_6X6_250");
  bool april = dict == "DICT_APRILTAG_36h11";
  if ((!april && dict != "DICT_6X6_250") || size <= 0) {
    RCLCPP_ERROR(node->get_logger(), "Invalid dictionary or marker size");
    return 1;
  }
  cv::aruco::DetectorParameters options;
  options.cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;
  cv::aruco::ArucoDetector detector(cv::aruco::getPredefinedDictionary(
    april ? cv::aruco::DICT_APRILTAG_36h11 : cv::aruco::DICT_6X6_250), options);
  tf2_ros::TransformBroadcaster tf(node);
  auto pose = node->create_publisher<Pose>("/aruco/pose", 10);
  std::map<int, rclcpp::Publisher<Pose>::SharedPtr> poses;
  for (int id=1; id<=4; ++id)
    poses[id] = node->create_publisher<Pose>("/aruco/id_"+std::to_string(id)+"/pose", 10);
  auto pub = node->create_publisher<Image>("/aruco/result", 10);
  Info::ConstSharedPtr info;
  auto params = node->create_subscription<Info>("/camera_info", 10, [&](Info::ConstSharedPtr m) {
    info = m;
  });
  auto sub = node->create_subscription<Image>("/image_raw", 1, [&](Image::ConstSharedPtr msg) {
    if (!info || info->k[0] <= 0 || info->width != msg->width || info->height != msg->height) return;
    cv::Mat k = cv::Mat(info->k, true).reshape(1, 3);
    auto frame = cv_bridge::toCvCopy(msg, "bgr8");
    std::vector<std::vector<cv::Point2f>> corners;
    std::vector<int> ids;
    detector.detectMarkers(frame->image, corners, ids);
    cv::aruco::drawDetectedMarkers(frame->image, corners, ids);
    std::ostringstream summary;
    for (size_t i=0; i<ids.size(); ++i) {
      int id = ids[i];
      float h = (multi && (id==3 || id==4) ? 0.040 : size) / 2;
      std::vector<cv::Point3f> square{{-h,h,0},{h,h,0},{h,-h,0},{-h,-h,0}};
      cv::Vec3d r, t;
      if (!cv::solvePnP(square, corners[i], k, info->d, r, t) || t[2] <= 0) continue;
      cv::drawFrameAxes(frame->image, k, info->d, r, t, 0.03);
      cv::Matx33d a;
      cv::Rodrigues(r, a);
      tf2::Quaternion q;
      tf2::Matrix3x3(a(0,0),a(0,1),a(0,2),a(1,0),a(1,1),a(1,2),a(2,0),a(2,1),a(2,2)).getRotation(q);
      geometry_msgs::msg::TransformStamped transform;
      transform.header = msg->header;
      transform.child_frame_id = (april ? "april_" : "aruco_") + std::to_string(id);
      transform.transform = tf2::toMsg(tf2::Transform(q, {t[0],t[1],t[2]}));
      tf.sendTransform(transform);
      Pose m;
      m.header = msg->header;
      m.pose.position.x = t[0];
      m.pose.position.y = t[1];
      m.pose.position.z = t[2];
      m.pose.orientation = transform.transform.rotation;
      pose->publish(m);
      if (poses.count(id)) poses.at(id)->publish(m);
      summary << " " << id << "=" << t;
    }
    pub->publish(*frame->toImageMsg());
    RCLCPP_INFO_THROTTLE(node->get_logger(), *node->get_clock(), 1000,
                         "Markers: %zu%s", ids.size(), summary.str().c_str());
  });
  rclcpp::spin(node);
  rclcpp::shutdown();
}
```

### 19.3.5 运行ArUco检测

先构建检测程序。

```bash
source ~/.config/ros2-course-com260-ch30-ch32/env.bash
repo=~/ROS2_RISCV_COM260_CH30_CH32/src_k3_com260_kit
ws=~/ros2_arm_com260_vision_ws
cd "$ws/src"
for file in CMakeLists.txt package.xml; do
  sed 's/tag_pose_cpp/ch19_aruco/g' "$repo/tag_pose_cpp/$file" > "ch19_aruco/$file"
done
cd "$ws"
CMAKE_BUILD_PARALLEL_LEVEL=3 MAKEFLAGS=-j3 python3 -m colcon build \
  --packages-select ch19_aruco --executor sequential --symlink-install \
  --cmake-args -DVISION_DEPS="$HOME/ros2_course_com260_ch30_ch32_deps/root"
source ~/ros2_arm_com260_vision_ws/install/setup.bash
cd ~/ros2_course_com260_ch30_ch32_deps
```

**COM260 终端 1**

```bash
ros2 run vision_camera_cpp sim_camera --ros-args -p scene:=tags
```

**COM260 终端 2**

```bash
ros2 run ch19_aruco aruco_detector --ros-args -p multi_size:=true
```

**x86 终端 1**

```bash
vision ros2 run rqt_image_view rqt_image_view /aruco/result
```

**COM260 终端 3**

```bash
ros2 topic echo --once /aruco/pose geometry_msgs/msg/PoseStamped
ros2 topic echo --once /aruco/id_1/pose geometry_msgs/msg/PoseStamped
```

![四个 ArUco 标签的坐标轴](images/ch32/markers.png)

[四个 ArUco 标签的坐标轴动图（GIF）](images/ch32/markers.gif) · [观看视频（MP4）](images/ch32/markers.mp4)

### 19.3.6 坐标变换验证

保持标签相机和检测节点运行。在 COM260 终端 3 查看相机到标签的变换。

```bash
ros2 run tf2_ros tf2_echo camera_link aruco_1
```

打开 RViz，Fixed Frame 选择 `camera_link`，添加 TF 查看各标签坐标系。

```bash
vision rviz2 -d /course/rviz/vision_tags.rviz
```

![RViz 标签坐标系](images/ch32/tags-tf.png)

[RViz 标签坐标系动图（GIF）](images/ch32/tags-tf.gif) · [观看视频（MP4）](images/ch32/tags-tf.mp4)

记录坐标后退出查询与 RViz，停止当前图像源、检测和显示窗口。

### 19.3.7 准备手眼标定

**x86 终端 1**

```bash
vision ros2 launch xarm_moveit_config demo.launch.py gazebo:=false
```

**COM260 终端 1，等待 MoveIt 就绪后启动**

```bash
ros2 run handeye_motion_cpp sample_poses --ros-args \
  --params-file "$HOME/.config/ros2-course-com260-ch28-ch29/moveit-client.yaml" \
  -p use_sim_time:=false
```

等终端打印 `Settled 0` 再启动腕部场景。此时记录标签相对末端的固定安装方向。采样过程中不要重启相机。

**COM260 终端 2**

```bash
ros2 run vision_camera_cpp sim_camera --ros-args -p scene:=wrist
```

**COM260 终端 3**

```bash
ros2 run ch19_aruco aruco_detector --ros-args -p marker_size:=0.094
```

**x86 终端 2**

```bash
vision ros2 run rqt_image_view rqt_image_view /aruco/result
```

观察标签上的三根坐标轴。此处相机固定在基座外，94 mm 标签随 `gripper_centor_link` 移动，标签中心与末端参考点重合。相机根据 MoveIt 的末端变换生成图像，检测节点从像素角点估计位姿。

![末端标签跟踪](images/ch32/wrist.png)

[末端标签跟踪动图（GIF）](images/ch32/wrist.gif) · [观看视频（MP4）](images/ch32/wrist.mp4)

### 19.3.8 编写手眼标定launch文件

在 x86 查看 `course_support/k3_com260_kit/launch/handeye_calibration.launch.py`。配置相机、标记和机器人两端的坐标系，保持 `eye_on_base`。

```python
"""Calibrate the fixed camera against the xArm wrist marker."""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    path = get_package_share_directory('easy_handeye2') + '/launch/calibrate.launch.py'
    return LaunchDescription([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path),
        launch_arguments={
            'name': 'xarm', 'calibration_type': 'eye_on_base',
            'robot_base_frame': 'base_link', 'robot_effector_frame': 'gripper_centor_link',
            'tracking_base_frame': 'camera_link', 'tracking_marker_frame': 'aruco_1'
        }.items())])
```

### 19.3.9 执行手眼标定

**x86 终端 3**

```bash
vision ros2 launch /course/launch/handeye_calibration.launch.py
```

1. 检查起始姿态。确认 RViz 中机械臂静止，标签四角都在画面内，终端持续输出 `Markers: 1`。
2. 在 x86 终端 2 关闭图像窗口，减少采样时的图像传输。保持板端标签检测运行。在 COM260 终端 1 按一次回车，程序选取下一姿态、规划并执行。等 `Settled 1` 出现，画面稳定后在标定窗口点 **Take Sample** 一次。
3. 按相同顺序采集到 `Settled 17`。每次先确认样本数增加 1，再执行下一次运动。第 18 个姿态留作检验。
4. 在算法下拉框选择 `OpenCV/Daniilidis`，点 **Compute** 计算外参，再点 **Save**。记录平移和四元数。先关闭标定窗口，再在 x86 终端 3 按 Ctrl+C，停止标定服务和临时 TF。保持机械臂、相机与检测节点运行。

仿真相机朝下，外参的旋转接近 180°。在这组姿态上，默认 Tsai-Lenz 的结果偏离相机安装位置。用 Daniilidis 求解后，还要用第 18 个姿态检查误差。

ROS 2 版 easy_handeye2 负责采样与求解。原操作中的起始姿态检查由 RViz 和标签画面完成，Next Pose、Plan、Execute 由 `sample_poses` 依次执行。也可在 x86 新终端用下列服务代替窗口按钮，同一姿态只选一种采样方式。

```bash
# 每到一个新姿态，稳定后调用一次
vision ros2 service call /easy_handeye2/calibration/take_sample easy_handeye2_msgs/srv/TakeSample '{}'
# 17 组样本齐全后依次执行，检查 success、valid 和保存路径
vision ros2 service call /easy_handeye2/calibration/set_algorithm easy_handeye2_msgs/srv/SetAlgorithm '{new_algorithm: OpenCV/Daniilidis}'
vision ros2 service call /easy_handeye2/calibration/compute_calibration easy_handeye2_msgs/srv/ComputeCalibration '{}'
vision ros2 service call /easy_handeye2/calibration/save_calibration easy_handeye2_msgs/srv/SaveCalibration '{}'
```

![xArm 采样动作](images/ch32/sampling.png)

[xArm 采样动作动图（GIF）](images/ch32/sampling.gif) · [观看视频（MP4）](images/ch32/sampling.mp4)

### 19.3.10 查看标定结果

**x86 终端 3**

```bash
vision bash -c 'cp ~/.ros2/easy_handeye2/calibrations/xarm.calib /data/xarm.yaml'
cat ~/ros2_course_com260_ch30_ch32_humble_ws/xarm.yaml
```

**能连接两端的电脑**

```bash
scp -3 duomaomao:ros2_course_com260_ch30_ch32_humble_ws/xarm.yaml com260:ros2_course_com260_ch30_ch32_deps/xarm.yaml
```

核对 `parameters` 中的父子坐标系及 `transform` 中的平移与旋转。

### 19.3.11 使用标定结果发布TF

打开 `~/ros2_arm_com260_vision_ws/src/ch19_aruco/src/calibration_tf_publisher.cpp`。从保存的文件发布静态变换。

```cpp
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <yaml-cpp/yaml.h>

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("calibration_tf_publisher");
  geometry_msgs::msg::TransformStamped tf;
  try {
    const auto data = YAML::LoadFile(node->declare_parameter<std::string>("calibration_file", ""));
    const auto params = data["parameters"];
    auto type = params["calibration_type"].as<std::string>();
    if (type != "eye_on_base" && type != "eye_in_hand") throw std::runtime_error("Unknown mounting");
    tf.header.frame_id = params[type == "eye_on_base" ? "robot_base_frame" : "robot_effector_frame"].as<std::string>();
    tf.child_frame_id = params["tracking_base_frame"].as<std::string>();
    const auto t = data["transform"]["translation"], r = data["transform"]["rotation"];
    auto &p = tf.transform.translation;
    p.x = t["x"].as<double>();
    p.y = t["y"].as<double>();
    p.z = t["z"].as<double>();
    auto &q = tf.transform.rotation;
    q.x = r["x"].as<double>();
    q.y = r["y"].as<double>();
    q.z = r["z"].as<double>();
    q.w = r["w"].as<double>();
    const double norm = q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
    if (!(std::abs(norm-1)<0.001) || !std::isfinite(p.x+p.y+p.z))
      throw std::runtime_error("Invalid transform");
  } catch (const std::exception &e) {
    RCLCPP_ERROR(node->get_logger(), "%s", e.what());
    return 1;
  }
  tf.header.stamp = node->now();
  tf2_ros::StaticTransformBroadcaster broadcaster(node);
  broadcaster.sendTransform(tf);
  RCLCPP_INFO(node->get_logger(), "%s -> %s", tf.header.frame_id.c_str(), tf.child_frame_id.c_str());
  rclcpp::spin(node);
  rclcpp::shutdown();
}
```

### 19.3.12 配置CMakeLists.txt并编译运行

在 COM260 终端 4 重新构建，其他运行中的节点保持不变。

```bash
source ~/.config/ros2-course-com260-ch30-ch32/env.bash
repo=~/ROS2_RISCV_COM260_CH30_CH32/src_k3_com260_kit
ws=~/ros2_arm_com260_vision_ws
cd "$ws/src"
for file in CMakeLists.txt package.xml; do
  sed 's/tag_pose_cpp/ch19_aruco/g' "$repo/tag_pose_cpp/$file" > "ch19_aruco/$file"
done
cd "$ws"
CMAKE_BUILD_PARALLEL_LEVEL=3 MAKEFLAGS=-j3 python3 -m colcon build \
  --packages-select ch19_aruco --executor sequential --symlink-install \
  --cmake-args -DVISION_DEPS="$HOME/ros2_course_com260_ch30_ch32_deps/root"
source ~/ros2_arm_com260_vision_ws/install/setup.bash
cd ~/ros2_course_com260_ch30_ch32_deps
```

**COM260 终端 4**

```bash
ros2 run ch19_aruco calibration_tf_publisher --ros-args -p calibration_file:=xarm.yaml
```

**COM260 终端 5**

```bash
ros2 run tf2_ros tf2_echo base_link camera_link
```

**COM260 终端 6**

```bash
ros2 run ch19_aruco marker_in_base
```

在 x86 终端 2 用 `vision ros2 run rqt_image_view rqt_image_view /aruco/result` 重新观察标签。在 COM260 终端 1 再按一次回车，等待 `Settled 18`，把打印的末端位置和终端 6 的标签中心坐标逐项相减，单位为 m。注意四元数 `q` 与 `−q` 表示同一旋转。结束时依次停止板端的相机、检测、查询与广播节点，关闭图像窗口，最后在 x86 终端 1 按 Ctrl+C 退出 MoveIt。提前结束采样可输入 `q` 并回车。

## 实验结果与分析
- 检查仿真相机发布的 `/image_raw` 与 `/camera_info` 的分辨率和帧名。
- cv_bridge实现了ROS Image和OpenCV图像格式的双向转换
- Canny边缘检测可以提取图像中的边缘特征
- 相机标定获取了内参矩阵和畸变系数, 可用于图像矫正
- HSV颜色检测通过设定H/S/V范围可以准确提取目标颜色的区域
- 从 YOLOv8n 的 80 类 COCO 输出中读取当前画面内的类别、置信度和检测框，比较两种后端的耗时。
- 颜色检测结合形状分析可以更准确地进行目标识别
- YOLO的推理速度取决于模型大小和硬件配置
- ArUco检测节点成功识别标签并估计6D位姿
- TF广播使得标签坐标系在ROS2系统中可用
- easy_handeye完成了眼在手外标定, 建立了base_link到camera_link的变换关系
- 标定精度受标定板质量和采样姿势多样性影响

## 思考题
1. 相机标定中每个进度条(X/Y/Size/Skew)代表什么? 为什么需要多样化的标定板姿态?
2. 畸变矫正对后续视觉任务(如目标检测、位姿估计)有什么影响?
3. BGR8和RGB8格式有什么区别? 在OpenCV中应使用哪种?
4. 如何在没有标定板的情况下估算相机内参?
5. HSV颜色空间相比RGB有什么优势? 为什么颜色检测通常使用HSV?
6. YOLOv8的n/s/m/l/x模型之间有什么区别? 如何选择合适的模型?
7. torch模型和ONNX模型在推理性能上有何差异?
8. 如何训练自定义的YOLOv8模型来检测特定物体?
9. ArUco和AprilTag有什么区别? 各有什么优缺点?
10. 眼在手外(eye-to-hand)和眼在手上(eye-in-hand)标定的区别和适用场景?
11. 标定精度受哪些因素影响? 如何提高标定精度?
12. 在标定过程中, 如何判断样本点是否有效?
