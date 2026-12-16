# 第30章 ROS2图像接口与相机标定

> **课程**：ROS 2 C++17 编程（COM260 Kit / Humble）
>
> **章节**：第30章
>
> **课时**：2 课时（90 分钟）
>
> **教学方式**：讲授 + 演示

---

在[公共环境](../lab_manuals_k3_com260_kit/ch00_common_setup.md#ch30)完成本章准备。每开一个终端，先按[新终端说明](../lab_manuals_k3_com260_kit/ch00_common_setup.md#ch30)加载板端环境或定义 `vision`。每个长时间运行的命令各占一个终端。换示例前按 Ctrl+C 停止上一组节点。

## 学习目标

本章学习目标包括：掌握sensor_msgs/Image消息结构与CameraInfo相机内参消息，学会使用cv_bridge进行ROS2图像与OpenCV格式互转，理解image_transport图像传输机制，学会usb_cam驱动的安装与使用，并掌握相机标定的原理和实践方法。

## 30.1 ROS2图像消息

### 30.1.1 Image消息结构

ROS2中使用`sensor_msgs/Image`作为标准图像消息格式：

```
sensor_msgs/Image
  - header          # 消息头 (stamp, frame_id)
  - height          # 图像高度 (像素)
  - width           # 图像宽度 (像素)
  - encoding        # 编码格式 (rgb8, bgr8, mono8...)
  - is_bigendian    # 字节序
  - step            # 行字节数 (width * bytes_per_pixel)
  - data            # 原始图像数据 (uint8数组)
```

`encoding`字段决定了图像数据的解释方式：

| encoding值 | OpenCV类型 | 说明 |
|-----------|-----------|------|
| mono8 | CV_8UC1 | 8位灰度图 |
| mono16 | CV_16UC1 | 16位灰度图 |
| bgr8 | CV_8UC3 | BGR彩色图（OpenCV默认） |
| rgb8 | CV_8UC3 | RGB彩色图 |
| bgra8 | CV_8UC4 | BGR带Alpha通道 |
| rgba8 | CV_8UC4 | RGB带Alpha通道 |
| 32FC1 | CV_32FC1 | 32位浮点深度图 |

### 30.1.2 CompressedImage消息

对于高分辨率图像，使用压缩消息可以减少带宽占用：

```
sensor_msgs/CompressedImage
  - header
  - format          # 压缩格式 (jpeg, png, bmp)
  - data            # 压缩数据
```

### 30.1.3 CameraInfo消息

相机内参通过`/camera_info`话题发布：

```
sensor_msgs/CameraInfo
  - header
  - height, width           # 图像分辨率
  - distortion_model        # 畸变模型 (plumb_bob, rational...)
  - d                       # 畸变系数 [k1, k2, p1, p2, k3]
  - k                       # 内参矩阵 [fx, 0, cx; 0, fy, cy; 0, 0, 1]
  - r                       # 校正矩阵 (3x3)
  - p                       # 投影矩阵 (3x4)
  - binning_x, binning_y    # 合并像素
  - roi                     # 感兴趣区域
```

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

**COM260 终端 1**

```bash
ros2 run vision_camera_cpp sim_camera --ros-args -p scene:=shapes
```

**COM260 终端 2**

```bash
ros2 run vision_camera_cpp image_viewer
```

观察宽、高、编码及内参。`K[0], K[4], K[2], K[5]` 分别是 `fx, fy, cx, cy`。在无桌面的板端由 x86 显示图像。

### 30.1.4 官方要点——sensor_msgs/Image 官方定义与 cv_bridge 官方教程

> 本节内容综合翻译自 ROS 2 官方文档（sensor_msgs 与 image_transport 接口定义）、image_pipeline 官方文档（camera_calibration 包）、usb_cam 官方仓库文档与 OpenCV 官方标定教程，另参考 The Construct 的 ROS 2 视觉课程与 Robotics Back-End 的相机标定教程。原文均为英文，此处为中文编译，供课后巩固与进阶阅读。

`sensor_msgs/msg/Image` 的 `header` 携带时间戳和坐标系，`step` 是每行的字节数（含对齐），`data` 的字节数应等于 `height × step`。通过 `cv_bridge::toCvCopy` 获取可修改的副本，处理后用 `toImageMsg()` 转回 ROS 消息并保留原始头部。

## 30.2 cv_bridge图像转换

### 30.2.1 CvBridge核心用法

cv_bridge提供了ROS2 Image ↔ OpenCV cv::Mat的双向转换：

```
ROS2 Image ──toCvCopy()──→ OpenCV Mat
OpenCV Mat ──toImageMsg()──→ ROS2 Image
```

```cpp
#include "camera.hpp"

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("cv_bridge_demo");
  auto show = node->create_publisher<Image>("/image_show", 10);
  auto processed = node->create_publisher<Image>("/image_processed", 10);
  auto sub = node->create_subscription<Image>("/image_raw", 10, [&](Image::ConstSharedPtr msg) {
    auto frame = cv_bridge::toCvCopy(msg, "bgr8");
    cv::Mat gray;
    cv::cvtColor(frame->image, gray, cv::COLOR_BGR2GRAY);
    processed->publish(*cv_bridge::CvImage(msg->header, "mono8", gray).toImageMsg());
    cv::rectangle(frame->image, {30, 30}, {90, 100}, {0, 140, 255}, cv::FILLED);
    show->publish(*frame->toImageMsg());
  });
  rclcpp::spin(node);
  rclcpp::shutdown();
}
```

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

橙色矩形绘制在副本上。切换到 `/image_processed` 可观察不带矩形的灰度图。

![橙色矩形与图像转换](../lab_manuals_k3_com260_kit/images/ch30/bridge.png)

[橙色矩形与图像转换动图（GIF）](../lab_manuals_k3_com260_kit/images/ch30/bridge.gif) · [观看视频（MP4）](../lab_manuals_k3_com260_kit/images/ch30/bridge.mp4)

### 30.2.2 编码格式对应表

| ROS 图像编码 | OpenCV 类型 | 通道顺序 |
|---|---|---|
| `mono8` / `mono16` | `CV_8UC1` / `CV_16UC1` | 灰度 |
| `bgr8` / `rgb8` | `CV_8UC3` | 蓝绿红 / 红绿蓝 |
| `bgra8` / `rgba8` | `CV_8UC4` | 最后一个通道为透明度 |
| `16UC1` / `32FC1` | `CV_16UC1` / `CV_32FC1` | 常用于深度图 |

从矩阵类型无法区分 BGR 与 RGB。使用 `cv_bridge::toCvShare(msg, "bgr8")` 请求 BGR 格式，只读访问时保留返回对象的生命周期。

### 30.2.3 图像发布节点

通过定时器生成图像，把图像与相机信息设为相同的时间戳和坐标系。下面是[sim_camera.cpp](../src_k3_com260_kit/vision_camera_cpp/src/sim_camera.cpp)的发布部分。

```cpp
info.header.stamp = node->now();
info.header.frame_id = "camera_link";
params->publish(info);
images->publish(*cv_bridge::CvImage(info.header, "bgr8", frame).toImageMsg());
```

**COM260**

```bash
ros2 run vision_camera_cpp sim_camera --ros-args -p scene:=shapes
```

**x86**

```bash
vision ros2 run rqt_image_view rqt_image_view /image_raw
```

![相机数据回放](../lab_manuals_k3_com260_kit/images/ch30/replay.png)

[相机数据回放动图（GIF）](../lab_manuals_k3_com260_kit/images/ch30/replay.gif) · [观看视频（MP4）](../lab_manuals_k3_com260_kit/images/ch30/replay.mp4)

## 30.3 image_transport

### 30.3.1 image_transport基础

ROS2中image_transport提供了图像发布与订阅的抽象层，支持原始图像和压缩图像的自动切换：

```bash
ros2 pkg prefix image_transport
ros2 pkg prefix compressed_image_transport
```

### 30.3.2 使用image_transport发布图像

发布端以 `/camera/image` 为基础话题，转发原始帧。插件在有压缩订阅者时编码。

```cpp
auto node = std::make_shared<rclcpp::Node>("image_transport_demo");
image_transport::ImageTransport transport(node);
auto pub = transport.advertise("/camera/image", 10);
auto out = node->create_publisher<Image>("/image_received", 10);
auto sub = node->create_subscription<Image>("/image_raw", 10,
  [&](Image::ConstSharedPtr msg) { pub.publish(msg); });
```

### 30.3.3 使用image_transport订阅图像

```cpp
#include "camera.hpp"
#include <image_transport/image_transport.hpp>

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("image_transport_demo");
  image_transport::ImageTransport transport(node);
  auto pub = transport.advertise("/camera/image", 10);
  auto out = node->create_publisher<Image>("/image_received", 10);
  auto sub = node->create_subscription<Image>("/image_raw", 10,
    [&](Image::ConstSharedPtr msg) { pub.publish(msg); });
  auto received = image_transport::create_subscription(node.get(), "/camera/image",
    [&](const Image::ConstSharedPtr &msg) {
      out->publish(*msg);
      RCLCPP_INFO_THROTTLE(node->get_logger(), *node->get_clock(), 1000,
        "Decoded %ux%u %s", msg->width, msg->height, msg->encoding.c_str());
    }, node->declare_parameter<std::string>("transport", "compressed"));
  rclcpp::spin(node);
  rclcpp::shutdown();
}
```

**COM260 终端 1**

```bash
ros2 run vision_camera_cpp sim_camera --ros-args -p scene:=shapes
```

**COM260 终端 2**

```bash
ros2 run vision_camera_cpp image_transport_demo
```

**x86 终端 1**

```bash
vision ros2 run rqt_image_view rqt_image_view /image_received
```

在另一 COM260 终端检查压缩格式。将节点参数改为 `-p transport:=raw` 可以比较原始传输。

```bash
ros2 topic echo --once /camera/image/compressed sensor_msgs/msg/CompressedImage --field format
```

![JPEG 解码图像](../lab_manuals_k3_com260_kit/images/ch30/transport.png)

[JPEG 解码图像动图（GIF）](../lab_manuals_k3_com260_kit/images/ch30/transport.gif) · [观看视频（MP4）](../lab_manuals_k3_com260_kit/images/ch30/transport.mp4)

### 30.3.4 官方要点——image_transport 官方插件机制

image_transport 官方文档（image_common 项目）说明它并非一个 publisher，而是"话题重发布器"：同一图像在 `/camera/image_raw`（raw）与 `/camera/image_raw/compressed`（sensor_msgs/CompressedImage）等多个后缀话题上共存，订阅端按需选择传输格式。官方定义的五个标准插件——raw、compressed（JPEG/PNG）、compressedDepth、theora 与 video——通过 pluginlib 动态加载，`image_transport::CameraPublisher` 还能把 Image 与 CameraInfo 同步发布。练习第 5 题的压缩发布在官方文档中就是 `advertise()` + `publish()` 的直接替换，无需修改算法代码；ros2 humble 后官方还加入了参数化压缩质量（jpeg_quality）的说明。

## 30.4 usb_cam驱动

### 30.4.1 安装usb_cam

容器构建时安装 `ros-humble-usb-cam`。在 x86 终端查询软件包及可执行文件。

```bash
vision ros2 pkg prefix usb_cam
vision ros2 pkg executables usb_cam
```

### 30.4.2 配置和启动usb_cam

仿真使用 `sim_camera` 提供同名的图像和内参话题。`usb_cam` 是 USB 视频设备的驱动，查看驱动入口后，在 COM260 上启动仿真相机。

**COM260**

```bash
ros2 run vision_camera_cpp sim_camera --ros-args -p scene:=shapes
```

**x86**

```bash
vision ros2 topic list
vision ros2 run rqt_image_view rqt_image_view /image_raw
```

### 30.4.3 usb_cam参数配置

以下为 USB 驱动参数文件 `usb_cam_params.yaml` 的示例。设备路径由插入相机的主机决定。

```yaml
usb_cam:
  ros__parameters:
    video_device: /dev/video0
    image_width: 640
    image_height: 480
    framerate: 30.0
    pixel_format: mjpeg2rgb
    camera_name: usb_cam
    frame_id: camera_link
```

启动带参数的usb_cam：

仅在能访问视频设备且已安装驱动的 ROS 2 主机运行。课程仿真容器无需映射 `/dev/video0`。

```bash
ros2 run usb_cam usb_cam_node_exe --ros-args -r __node:=usb_cam --params-file usb_cam_params.yaml
```

### 30.4.4 多摄像头支持

分别设置设备路径和相机帧，用命名空间隔离两个驱动。仿真可使用同样的话题重映射方法，在两个 COM260 终端分别运行。

**终端 1**

```bash
ros2 run vision_camera_cpp sim_camera --ros-args -p scene:=shapes -r __node:=left_camera -r /image_raw:=/left/image_raw -r /camera_info:=/left/camera_info -r /camera/set_camera_info:=/left/set_camera_info
```

**终端 2**

```bash
ros2 run vision_camera_cpp sim_camera --ros-args -p scene:=board -r __node:=right_camera -r /image_raw:=/right/image_raw -r /camera_info:=/right/camera_info -r /camera/set_camera_info:=/right/set_camera_info
```

## 30.5 相机标定原理

### 30.5.1 标定原理

相机将三维世界坐标映射到像素平面，内参矩阵 K 描述了这一映射关系：

```
    [ fx   0   cx ]
K = [ 0    fy  cy ]
    [ 0    0    1 ]
```

其中：fx, fy 为焦距（像素单位），cx, cy 为光心坐标（像素）。

畸变参数包括两类：径向畸变参数为 k1, k2, k3（桶形/枕形畸变），切向畸变参数为 p1, p2（镜头与传感器不平行）。

畸变校正公式：

```
x_corrected = x * (1 + k1*r² + k2*r⁴ + k3*r⁶) + 2*p1*xy + p2*(r² + 2x²)
y_corrected = y * (1 + k1*r² + k2*r⁴ + k3*r⁶) + p1*(r² + 2y²) + 2*p2*xy
```

### 30.5.2 棋盘格标定板

标定板是相机标定的关键工具。常用标定图案有三种：**棋盘格（Chessboard）**为黑白交替方格，是最常用的标定图案；**对称圆点图案**由规则排列的圆形组成；**非对称圆点图案**则用于高精度标定。

生成标定板：

棋盘格有 9×7 个方格、8×6 个内部角点，格边长为 24.5 mm。仿真相机循环改变棋盘位置、距离和倾角。标定参数 `--size` 填内部角点数。

```cpp
cv::Mat board(700, 900, CV_8UC3, cv::Scalar::all(255));
for (int y = 0; y < 7; ++y)
  for (int x = 0; x < 9; ++x)
    if ((x+y)%2 == 0) cv::rectangle(board, {100*x,100*y,100,100}, {}, cv::FILLED);
```

### 30.5.3 camera_calibration使用

ROS 2 Humble 中安装和使用 camera_calibration：

**COM260 终端 1**

```bash
ros2 run vision_camera_cpp sim_camera --ros-args -p scene:=board
```

**x86 终端 1**

```bash
vision ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.0245 image:=/image_raw camera:=/camera
```

观察 X、Y、Size 和 Skew。四项都变绿后点 CALIBRATE，求解完成后依次点 SAVE、COMMIT。

![棋盘格采集与标定](../lab_manuals_k3_com260_kit/images/ch30/calibration.png)

[棋盘格采集与标定动图（GIF）](../lab_manuals_k3_com260_kit/images/ch30/calibration.gif) · [观看视频（MP4）](../lab_manuals_k3_com260_kit/images/ch30/calibration.mp4)

标定步骤为：先缓慢移动标定板，覆盖画面各个区域；再将标定板倾斜不同角度，并让标定板接近和远离相机；当X, Y, Size, Skew条变绿后，点击Calibrate；最后查看标定结果，点击Save保存。

标定完成后Save按钮保存结果到`/tmp/calibrationdata.tar.gz`。

### 30.5.4 标定结果加载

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

在 COM260 上从 YAML 文件读取矩阵和畸变系数。

```cpp
cv::Mat k, d;
const auto path = node->declare_parameter<std::string>("calibration_file", "");
if (!path.empty()) {
  auto data = YAML::LoadFile(path);
  k = cv::Mat(data["camera_matrix"]["data"].as<std::vector<double>>(), true).reshape(1, 3);
  d = cv::Mat(data["distortion_coefficients"]["data"].as<std::vector<double>>(), true);
}
```

### 30.5.5 完整标定集成示例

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

保持棋盘格相机运行，在另外两个终端启动校正和显示。

**COM260**

```bash
ros2 run vision_camera_cpp undistort --ros-args -p calibration_file:=ost.yaml
```

**x86**

```bash
vision ros2 run rqt_image_view rqt_image_view /undistort_comparison
```

左侧为输入，右侧为校正图。观察靠近画面边缘的棋盘格直线。若省略文件参数，节点使用当前 `/camera_info`。

![原图与去畸变结果](../lab_manuals_k3_com260_kit/images/ch30/comparison.png)

[原图与去畸变结果动图（GIF）](../lab_manuals_k3_com260_kit/images/ch30/comparison.gif) · [观看视频（MP4）](../lab_manuals_k3_com260_kit/images/ch30/comparison.mp4)

### 30.5.6 官方要点——camera_calibration 官方教程：从棋盘格到内参文件

标定程序按内部角点数查找棋盘。若棋盘有 8×6 个方格，参数应为 `7x5`。本章使用 8×6 个内部角点。SAVE 归档标定图片和参数，COMMIT 请求相机的 `set_camera_info` 服务写入内参。仿真节点重启后可从保存的 YAML 加载参数。

### 30.5.7 官方要点——OpenCV 官方标定教程与去畸变 API

OpenCV 通过多幅图像中的物点与像点求解相机矩阵和畸变系数。`cv::undistort` 直接校正图像。处理连续帧时也可用 `cv::initUndistortRectifyMap` 预先计算映射，再对每一帧调用 `cv::remap`。

## 30.6 OpenCV图像处理与ROS2集成

### 30.6.1 图像订阅与处理节点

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

**COM260 终端 1**

```bash
ros2 run vision_camera_cpp sim_camera --ros-args -p scene:=shapes
```

**COM260 终端 2**

```bash
ros2 run vision_camera_cpp image_processor
```

**x86 终端 1**

```bash
vision ros2 run rqt_image_view rqt_image_view /image_gray
```

![灰度图像](../lab_manuals_k3_com260_kit/images/ch30/gray.png)

[灰度图像动图（GIF）](../lab_manuals_k3_com260_kit/images/ch30/gray.gif) · [观看视频（MP4）](../lab_manuals_k3_com260_kit/images/ch30/gray.mp4)

在图像窗口切换到 `/image_edges`，观察 Canny 边缘。

![Canny 边缘](../lab_manuals_k3_com260_kit/images/ch30/edges.png)

[Canny 边缘动图（GIF）](../lab_manuals_k3_com260_kit/images/ch30/edges.gif) · [观看视频（MP4）](../lab_manuals_k3_com260_kit/images/ch30/edges.mp4)

### 30.6.2 常用图像处理函数

按比例缩放时，将目标尺寸留空，并设置水平、垂直缩放系数。若要指定输出尺寸，可将下方的缩放语句改为 `cv::resize(frame->image, scaled, {320, 240});`。下面的[图像处理节点](../src_k3_com260_kit/vision_camera_cpp/src/image_tools.cpp)把图像缩小到原宽高的 75%，绕中心逆时针旋转 15°，再给绿色区域绘制外接矩形和标签。左上角显示回调的平均帧率。

```cpp
#include "camera.hpp"

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("image_tools");
  auto pub = node->create_publisher<Image>("/image_tools", 1);
  cv::TickMeter timer;
  timer.start();
  auto sub = node->create_subscription<Image>("/image_raw", 1, [&](Image::ConstSharedPtr msg) {
    auto frame = cv_bridge::toCvShare(msg, "bgr8");
    cv::Mat scaled, rotated, green;
    cv::resize(frame->image, scaled, {}, 0.75, 0.75);
    cv::Point2f center(scaled.cols / 2.f, scaled.rows / 2.f);
    auto rotation = cv::getRotationMatrix2D(center, 15, 1);
    cv::warpAffine(scaled, rotated, rotation, scaled.size());

    cv::inRange(rotated, cv::Scalar(0, 180, 0), cv::Scalar(60, 255, 60), green);
    auto box = cv::boundingRect(green);
    if (!box.empty()) {
      cv::rectangle(rotated, box, {200, 80, 0}, 2);
      cv::putText(rotated, "green", box.tl() - cv::Point(0, 5), 0, 0.55, {200, 80, 0}, 2);
    }
    timer.stop();
    cv::putText(rotated, cv::format("FPS: %.1f", timer.getFPS()), {10, 30}, 0, 0.7, {0, 110, 0}, 2);
    timer.start();
    pub->publish(*cv_bridge::CvImage(msg->header, "bgr8", rotated).toImageMsg());
  });
  rclcpp::spin(node);
  rclcpp::shutdown();
}
```

**COM260 终端 1**

```bash
ros2 run vision_camera_cpp sim_camera --ros-args -p scene:=shapes
```

**COM260 终端 2**

```bash
ros2 run vision_camera_cpp image_tools
```

**x86 终端**

```bash
vision ros2 run rqt_image_view rqt_image_view /image_tools
```

检查输出尺寸为 480×360。观察旋转后的绿色矩形，标有 `green` 的方框应随目标移动。帧率随处理负载变化。关闭图像窗口，在两个板端终端依次停止处理节点和相机。

![缩放、旋转、帧率和目标框](../lab_manuals_k3_com260_kit/images/ch30/image-tools.png)

[缩放、旋转、帧率和目标框动图（GIF）](../lab_manuals_k3_com260_kit/images/ch30/image-tools.gif) · [观看视频（MP4）](../lab_manuals_k3_com260_kit/images/ch30/image-tools.mp4)

## 课后练习

1. 编写ROS2节点，订阅相机图像话题，将彩色图像转换为灰度图并重新发布。

2. 使用usb_cam驱动启动USB摄像头，查看其发布的/image_raw和/camera_info话题内容。

3. 使用camera_calibration工具对相机进行标定，保存标定结果并编写节点加载标定参数。

4. 编写节点，对输入的图像进行畸变校正，并发布校正后的图像话题。

5. 实现一个图像传输节点，使用image_transport发布压缩图像，并在订阅端显示。

---

## 仿真结合实例（当前仓库）：Gazebo 相机的 Image 与 CameraInfo 校验

### 目标与知识点对应

用机器人相机核对图像和内参，在板端用 cv_bridge 读取图像。

### 运行步骤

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

![Gazebo 博物馆场景](../lab_manuals_k3_com260_kit/images/ch30/museum.png)

[Gazebo 博物馆场景动图（GIF）](../lab_manuals_k3_com260_kit/images/ch30/museum.gif) · [观看视频（MP4）](../lab_manuals_k3_com260_kit/images/ch30/museum.mp4)

![机器人相机视野](../lab_manuals_k3_com260_kit/images/ch30/gazebo-camera.png)

[机器人相机视野动图（GIF）](../lab_manuals_k3_com260_kit/images/ch30/gazebo-camera.gif) · [观看视频（MP4）](../lab_manuals_k3_com260_kit/images/ch30/gazebo-camera.mp4)

### 观察结果与边界

Gazebo 的相机分辨率与棋盘格场景不同。计算投影时使用本路 CameraInfo。

### 源码

[image_viewer.cpp](../src_k3_com260_kit/vision_camera_cpp/src/image_viewer.cpp) · [仿真启动文件](../src_k3_pico_itx/robot_sim_demo/launch/gazebo2.launch.py)

学习材料：
- ROS 2 官方消息定义 —— sensor_msgs/Image 与 CameraInfo：https://docs.ros.org/
- image_pipeline 官方文档 —— camera_calibration：https://docs.ros.org/ 、https://github.com/ros-perception/image_pipeline
- usb_cam 官方仓库文档：https://github.com/ros-drivers/usb_cam
- image_transport 官方文档：https://github.com/ros-perception/image_common
- OpenCV 官方标定教程：https://docs.opencv.org/
