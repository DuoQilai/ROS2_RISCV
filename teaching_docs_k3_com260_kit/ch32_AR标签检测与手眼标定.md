# 第32章 AR标签检测与手眼标定

> **课程**：ROS 2 C++17 编程（COM260 Kit / Humble）
>
> **章节**：第32章
>
> **课时**：2 课时（90 分钟）
>
> **教学方式**：讲授 + 演示

---

在[公共环境](../lab_manuals_k3_com260_kit/ch00_common_setup.md#ch32)完成本章准备。每开一个终端，先按[新终端说明](../lab_manuals_k3_com260_kit/ch00_common_setup.md#ch30)加载板端环境或定义 `vision`。每个长时间运行的命令各占一个终端。换示例前按 Ctrl+C 停止上一组节点。

## 学习目标

本章学习目标包括：掌握AprilTag和ArUco标签的检测方法；理解标签位姿估计原理；掌握手眼标定的两种方式（eye-in-hand/eye-to-hand）；学会使用easy_handeye进行手眼标定；理解坐标变换在视觉系统中的作用。

## 32.1 AR标签检测

### 32.1.1 什么是AR标签

AR（Augmented Reality）标签是用于视觉定位的标记图案，通过图像处理可以快速检测并计算出标签在三维空间中的位姿。常见的AR标签类型有：**ArUco**是OpenCV集成的开源标签系统；**AprilTag**比ArUco精度更高、误检率更低；**QR Code**是通用二维码，但位姿估计精度较低。

ArUco标签的配置参数：

| 字典 | 标记数 | 标记尺寸 |
|------|--------|---------|
| DICT_4X4_50 | 50 | 4×4 bits |
| DICT_5X5_100 | 100 | 5×5 bits |
| DICT_6X6_250 | 250 | 6×6 bits |
| DICT_7X7_1000 | 1000 | 7×7 bits |

### 32.1.2 ArUco标签生成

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

**COM260 终端 1**

```bash
ros2 run tag_pose_cpp generate_markers
```

单张标签为 200×200 像素，编号 1～4 用于本节，编号 5 供实验使用。`aruco_board.png` 为 600×400 像素的组合标定板，按 3 列 2 行排列，编号 0～5。每张标签的黑色外框边长为 0.04 m，相邻外框间隔为 0.01 m。不要把标定板的总宽度当成单张标签的边长。

**COM260 终端 1**，在生成图片的目录中启动仿真相机。

```bash
ros2 run vision_camera_cpp sim_camera --ros-args -p scene:=grid
```

**COM260 终端 2**

```bash
ros2 run tag_pose_cpp aruco_detector --ros-args -p marker_size:=0.04
```

**x86 终端**

```bash
vision ros2 run rqt_image_view rqt_image_view /aruco/result
```

观察六个坐标系是否跟随标定板移动，检查终端输出 `Markers: 6`。关闭图像窗口，依次停止检测节点和相机。

![3×2 ArUco 标定板与六个标签坐标系](../lab_manuals_k3_com260_kit/images/ch32/grid.png)

[3×2 ArUco 标定板与六个标签坐标系动图（GIF）](../lab_manuals_k3_com260_kit/images/ch32/grid.gif) · [观看视频（MP4）](../lab_manuals_k3_com260_kit/images/ch32/grid.mp4)

### 32.1.3 ArUco检测与位姿估计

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

**COM260 终端 1**

```bash
ros2 run vision_camera_cpp sim_camera --ros-args -p scene:=tags
```

**COM260 终端 2**

```bash
ros2 run tag_pose_cpp aruco_detector --ros-args -p multi_size:=true
```

**x86 终端 1**

```bash
vision ros2 run rqt_image_view rqt_image_view /aruco/result
```

坐标轴原点在标签中心。`/aruco/pose` 发布检测到的位姿。ROS 2 话题名中的各段不能以数字开头，按编号订阅时使用 `/aruco/id_1/pose`，TF 子坐标系仍为 `aruco_1`。

![四个 ArUco 标签的坐标轴](../lab_manuals_k3_com260_kit/images/ch32/markers.png)

[四个 ArUco 标签的坐标轴动图（GIF）](../lab_manuals_k3_com260_kit/images/ch32/markers.gif) · [观看视频（MP4）](../lab_manuals_k3_com260_kit/images/ch32/markers.mp4)

在新的 x86 终端加载 RViz 标签配置，观察四个坐标系。

```bash
vision rviz2 -d /course/rviz/vision_tags.rviz
```

![RViz 标签坐标系](../lab_manuals_k3_com260_kit/images/ch32/tags-tf.png)

[RViz 标签坐标系动图（GIF）](../lab_manuals_k3_com260_kit/images/ch32/tags-tf.gif) · [观看视频（MP4）](../lab_manuals_k3_com260_kit/images/ch32/tags-tf.mp4)

### 32.1.4 AprilTag检测

AprilTag是另一种流行的视觉标签系统：

OpenCV 4.10 自带 AprilTag 字典。在板端检查版本。

```bash
pkg-config --modversion opencv4
```

**COM260 终端 1**

```bash
ros2 run vision_camera_cpp sim_camera --ros-args -p scene:=april
```

**COM260 终端 2**

```bash
ros2 run tag_pose_cpp aruco_detector --ros-args -p dictionary:=DICT_APRILTAG_36h11 -p multi_size:=true
```

**x86 终端 1**

```bash
vision ros2 run rqt_image_view rqt_image_view /aruco/result
```

替换字典后仍由四个像素角点和内参求位姿。

![AprilTag 位姿](../lab_manuals_k3_com260_kit/images/ch32/april.png)

[AprilTag 位姿动图（GIF）](../lab_manuals_k3_com260_kit/images/ch32/april.gif) · [观看视频（MP4）](../lab_manuals_k3_com260_kit/images/ch32/april.mp4)

### 32.1.5 多标签检测

仿真中 1、2 号标签边长为 0.065 m，3、4 号为 0.040 m。`multi_size:=true` 为不同编号选择边长，避免把尺寸差异误判为距离差异。

```cpp
int id = ids[i];
float h = (multi && (id==3 || id==4) ? 0.040 : size) / 2;
std::vector<cv::Point3f> square{{-h,h,0},{h,h,0},{h,-h,0},{-h,-h,0}};
cv::Vec3d r, t;
if (!cv::solvePnP(square, corners[i], k, info->d, r, t) || t[2] <= 0) continue;
cv::drawFrameAxes(frame->image, k, info->d, r, t, 0.03);
cv::Matx33d a;
```

**COM260 新终端**

```bash
ros2 topic echo --once /aruco/id_1/pose geometry_msgs/msg/PoseStamped
ros2 run tf2_ros tf2_echo camera_link aruco_1
```

## 32.2 手眼标定原理

### 32.2.1 为什么需要手眼标定

手眼标定解决相机坐标系与机械臂坐标系之间的变换关系。视觉系统检测到目标在相机坐标系下的位姿后，需要将其变换到机械臂基座坐标系，才能由MoveIt2进行运动规划。

变换链：
```
object → camera_link → base_link → (MoveIt2) → end_effector
```

### 32.2.2 眼在手外（Eye-to-Hand）

相机固定安装在机械臂外部，与机械臂基座的相对位置不变。

```
标定板(固定于末端) → 相机视角 → 机械臂运动多个位姿
```

变换关系为：A表示机械臂末端在基座下的位姿（已知，正运动学），B表示标定板在相机下的位姿（已知，视觉检测），X表示相机在基座下的位姿（待求解）。

求解方程：AX = XB

### 32.2.3 眼在手上（Eye-in-Hand）

相机安装在机械臂末端，随机械臂运动。

```
标定板(固定于外部) → 相机视角 → 机械臂运动多个位姿
```

同样求解AX = XB，此时X为相机与机械臂末端的变换关系。

### 32.2.4 手眼标定数学原理

```
A * X = X * B

其中：
A = T_base_endeffector_current⁻¹ * T_base_endeffector_next
  = 机械臂末端的相对运动

B = T_camera_board_current * T_camera_board_next⁻¹
  = 标定板的相对运动

X = T_endeffector_camera（eye-in-hand）或 T_base_camera（eye-to-hand）
```

求解分为两步：先进行旋转部分求解（R_A * R_X = R_X * R_B），再进行平移部分求解（(R_A - I) * t_X = R_X * t_B - t_A）。

手眼标定需要同时记录两个位姿。用 `base_from_tool` 表示末端坐标系到基座的变换，用 `camera_from_tag` 表示标签到相机的变换。眼在手上时直接使用末端到基座的位姿。眼在手外时，先对 `base_from_tool` 求逆，再把两组位姿的旋转矩阵和平移向量按采样顺序传给 OpenCV。

下面是第 32.3.5 节中眼在手外的单次采样和求解方法。每次采样都要把同一时刻的两组数据成对写入。求解时由 OpenCV 计算相对运动。

```cpp
auto tool_from_base = base_from_tool.inv();
arm_r.emplace_back(tool_from_base.rotation());
arm_t.emplace_back(tool_from_base.translation());
tag_r.emplace_back(camera_from_tag.rotation());
tag_t.emplace_back(camera_from_tag.translation());
```

```cpp
cv::Matx33d r;
cv::Vec3d t;
cv::calibrateHandEye(arm_r, arm_t, tag_r, tag_t, r, t, cv::CALIB_HAND_EYE_DANIILIDIS);
```

得到的 `r` 和 `t` 将相机坐标转换到基座坐标。对标签中心，计算 `p_base = r * p_camera + t`。

## 32.3 手眼标定实践

### 32.3.1 easy_handeye功能包

ROS2中有easy_handeye功能包简化手眼标定流程：

容器构建时从源码安装 ROS 2 版 easy_handeye2。在 x86 终端检查标定服务程序。

```bash
vision ros2 pkg prefix easy_handeye2
vision ros2 pkg executables easy_handeye2
```

### 32.3.2 眼在手外标定流程

**步骤1：配置launch文件**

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
ros2 run tag_pose_cpp aruco_detector --ros-args -p marker_size:=0.094
```

**x86 终端 2**

```bash
vision ros2 run rqt_image_view rqt_image_view /aruco/result
```

观察标签上的三根坐标轴。此处相机固定在基座外，94 mm 标签随 `gripper_centor_link` 移动，标签中心与末端参考点重合。相机根据 MoveIt 的末端变换生成图像，检测节点从像素角点估计位姿。

**步骤2：启动标定**

**x86 终端 3**

```bash
vision ros2 launch /course/launch/handeye_calibration.launch.py
```

**步骤3：采集数据**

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

![xArm 采样动作](../lab_manuals_k3_com260_kit/images/ch32/sampling.png)

[xArm 采样动作动图（GIF）](../lab_manuals_k3_com260_kit/images/ch32/sampling.gif) · [观看视频（MP4）](../lab_manuals_k3_com260_kit/images/ch32/sampling.mp4)

![末端标签跟踪](../lab_manuals_k3_com260_kit/images/ch32/wrist.png)

[末端标签跟踪动图（GIF）](../lab_manuals_k3_com260_kit/images/ch32/wrist.gif) · [观看视频（MP4）](../lab_manuals_k3_com260_kit/images/ch32/wrist.mp4)

**步骤4：保存结果**

标定结果保存为YAML文件：

**x86 终端 3**

```bash
vision bash -c 'cp ~/.ros2/easy_handeye2/calibrations/xarm.calib /data/xarm.yaml'
cat ~/ros2_course_com260_ch30_ch32_humble_ws/xarm.yaml
```

**能连接两端的电脑**

```bash
scp -3 duomaomao:ros2_course_com260_ch30_ch32_humble_ws/xarm.yaml com260:ros2_course_com260_ch30_ch32_deps/xarm.yaml
```

```yaml
parameters:
  name: xarm
  calibration_type: eye_on_base
  robot_base_frame: base_link
  robot_effector_frame: gripper_centor_link
  tracking_base_frame: camera_link
  tracking_marker_frame: aruco_1
  freehand_robot_movement: true
  move_group_namespace: /
  move_group: manipulator
transform:
  translation:
    x: 0.4221085567059629
    y: -0.05056513071947618
    z: 1.3222145282403142
  rotation:
    x: -0.9999997189425086
    y: -0.00019070606876806894
    z: -0.0007007155409116447
    w: 0.00018639696813199338
```

### 32.3.3 发布标定结果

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

**COM260 终端 4**

```bash
ros2 run tag_pose_cpp calibration_tf_publisher --ros-args -p calibration_file:=xarm.yaml
```

**COM260 终端 5**

```bash
ros2 run tf2_ros tf2_echo base_link camera_link
```

**COM260 终端 6**

```bash
ros2 run tag_pose_cpp marker_in_base
```

在 x86 终端 2 用 `vision ros2 run rqt_image_view rqt_image_view /aruco/result` 重新观察标签。在 COM260 终端 1 再按一次回车，等待 `Settled 18`，把打印的末端位置和终端 6 的标签中心坐标逐项相减，单位为 m。注意四元数 `q` 与 `−q` 表示同一旋转。结束时依次停止板端的相机、检测、查询与广播节点，关闭图像窗口，最后在 x86 终端 1 按 Ctrl+C 退出 MoveIt。提前结束采样可输入 `q` 并回车。

### 32.3.4 眼在手上标定

眼在手上时，把相机固定到末端，标定板固定在环境中。以下是对应的参数替换。此构型下固定变换的父坐标系是末端，不能直接使用眼在手外的样本。

```yaml
calibration_type: eye_in_hand
robot_base_frame: base_link
robot_effector_frame: gripper_centor_link
tracking_base_frame: camera_link
tracking_marker_frame: aruco_1
```

### 32.3.5 手动标定步骤

手动标定时，由 [C++ 节点](../src_k3_com260_kit/tag_pose_cpp/src/manual_handeye.cpp)读取 TF、配对采样并求解。相机固定在机械臂外，标签中心与末端参考点重合。先停止上一示例的标定服务、静态外参发布器、相机、检测节点和机械臂仿真。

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
ros2 run tag_pose_cpp aruco_detector --ros-args -p marker_size:=0.094
```

**COM260 终端 4**，等终端 3 显示 `Markers: 1` 后启动。

```bash
ros2 run tag_pose_cpp manual_handeye
```

1. 在终端 1 按一次 Enter，让机械臂到达第 1 个姿态。等出现 `Settled 1`，再保持静止约 1.5 秒。
2. 在终端 4 按一次 Enter。程序按标签的时间戳查询末端位姿，输出 `Sample 1` 和标签在相机坐标系下的位置。若提示 `Retry this pose`，保持姿态不变，等 TF 和标签恢复后只在终端 4 重试。
3. 按同样顺序采集第 2～17 个姿态。检查两边的编号是否一致。第 17 组采完后，读取 `Camera to base` 后的 4×4 齐次变换矩阵。最后一列的前三个数为相机在基座坐标系下的位置，单位为 m。
4. 在终端 1 按 Enter 到达第 18 个姿态，待 `Settled 18` 后保持静止约 1.5 秒。在终端 4 按 Enter，用该姿态检验外参。比较标签中心和末端的位置，记录 `error`，单位为 mm。此姿态不参与求解。
5. 运动程序和手动标定程序完成后自动退出。提前结束时，在等待输入的两个终端分别输入 `q` 并回车。依次停止检测节点、相机和 MoveIt 仿真。

![手动配对采样、外参求解和第 18 个姿态检验](../lab_manuals_k3_com260_kit/images/ch32/manual.png)

[手动配对采样、外参求解和第 18 个姿态检验动图（GIF）](../lab_manuals_k3_com260_kit/images/ch32/manual.gif) · [观看视频（MP4）](../lab_manuals_k3_com260_kit/images/ch32/manual.mp4)

图中第 18 个姿态的定位偏差约为 5.78 mm。这个数值只对应图中的检验姿态。

以下代码中，`arm_r`、`arm_t` 存放基座到末端的旋转和平移，`tag_r`、`tag_t` 存放标签到相机的旋转和平移。

```cpp
#include <iostream>
#include <opencv2/calib3d.hpp>
#include <opencv2/core/affine.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

cv::Affine3d pose(const geometry_msgs::msg::Transform &msg)
{
  tf2::Transform tf;
  tf2::fromMsg(msg, tf);
  cv::Matx33d r;
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) r(i, j) = tf.getBasis()[i][j];
  const auto &p = msg.translation;
  return cv::Affine3d(r, cv::Vec3d(p.x, p.y, p.z));
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("manual_handeye");
  tf2_ros::Buffer tf(node->get_clock());
  tf2_ros::TransformListener listener(tf);
  std::vector<cv::Mat> arm_r, arm_t, tag_r, tag_t;
  cv::Affine3d base_from_camera;
  std::string line;
  while (rclcpp::ok()) {
    std::cout << "Enter at settled pose " << arm_r.size() + 1 << " (q to exit)" << std::endl;
    if (!std::getline(std::cin, line) || line == "q") break;
    try {
      auto tag = tf.lookupTransform("camera_link", "aruco_1", tf2::TimePointZero);
      rclcpp::Time stamp(tag.header.stamp);
      if ((node->now() - stamp).seconds() > 1.0) {
        std::cerr << "Stale marker. Retry this pose." << std::endl;
        continue;
      }
      auto tool = tf.lookupTransform("base_link", "gripper_centor_link", stamp,
                                     rclcpp::Duration::from_seconds(1));
      auto base_from_tool = pose(tool.transform);
      auto camera_from_tag = pose(tag.transform);
      if (arm_r.size() == 17) {
        auto center = base_from_camera * camera_from_tag.translation();
        std::cout << "Pose 18: " << center << " m, error = "
                  << 1000 * cv::norm(center - base_from_tool.translation()) << " mm" << std::endl;
        break;
      }
      auto tool_from_base = base_from_tool.inv();
      arm_r.emplace_back(tool_from_base.rotation());
      arm_t.emplace_back(tool_from_base.translation());
      tag_r.emplace_back(camera_from_tag.rotation());
      tag_t.emplace_back(camera_from_tag.translation());
      std::cout << "Sample " << arm_r.size() << ": " << camera_from_tag.translation() << " m" << std::endl;
      if (arm_r.size() == 17) {
        cv::Matx33d r;
        cv::Vec3d t;
        cv::calibrateHandEye(arm_r, arm_t, tag_r, tag_t, r, t, cv::CALIB_HAND_EYE_DANIILIDIS);
        base_from_camera = cv::Affine3d(r, t);
        std::cout << "Camera to base:\n" << base_from_camera.matrix << std::endl;
      }
    } catch (const tf2::TransformException &e) {
      std::cerr << e.what() << "\nRetry this pose." << std::endl;
    }
  }
  rclcpp::shutdown();
}
```

### 32.3.6 TF树与坐标变换

完整的TF树结构：

```
world
  └── base_link (虚拟关节)
       ├── arm_base (URDF)
       │   ├── link1
       │   │   ├── link2
       │   │   │   ├── link3
       │   │   │   │   ├── link4
       │   │   │   │   │   ├── link5
       │   │   │   │   │   │   └── tool0 (末端)
       │   │   │   │   │   └── camera_link (手眼标定)
       │   │   │   │   │       └── camera_color_optical_frame
       │   │   │   │   │           └── aruco_marker_frame (检测结果)
```

```cpp
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("marker_in_base");
  tf2_ros::Buffer buffer(node->get_clock());
  tf2_ros::TransformListener listener(buffer);
  auto timer = node->create_wall_timer(std::chrono::seconds(1), [&] {
    try {
      auto tf = buffer.lookupTransform("base_link", "aruco_1", tf2::TimePointZero);
      if ((node->now() - tf.header.stamp).seconds() > 1) return;
      auto p = tf.transform.translation;
      auto q = tf.transform.rotation;
      RCLCPP_INFO(node->get_logger(), "base_link: (%.4f, %.4f, %.4f) q=(%.4f, %.4f, %.4f, %.4f)",
                  p.x, p.y, p.z, q.x, q.y, q.z, q.w);
    } catch (const tf2::TransformException &e) {
      RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 5000, "%s", e.what());
    }
  });
  rclcpp::spin(node);
  rclcpp::shutdown();
}
```

```bash
ros2 run tag_pose_cpp marker_in_base
```

在 RViz 中将 Fixed Frame 设为 `base_link`，添加 TF，沿 `base_link → camera_link → aruco_1` 查看相机与目标的位置。

### 32.3.7 官方要点——OpenCV 官方 ArUco 文档、easy_handeye 标定教程与 TF2 官方坐标变换教程

**ArUco 字典与位姿估计** 选择 `cv::aruco::DICT_6X6_250`。检测器返回编号和有序角点，使用 `cv::solvePnP` 求标签到相机的旋转与平移。标签边长的单位决定了平移的单位。

**手眼标定的官方数学约定：AX=XB 与两种构型。**本章 32.2 节的核心方程在机器人视觉文献中即经典 A X = X B 问题：A 是相机两次观测间的变换（由标记位姿相除得到），B 是机械臂两次位姿间的变换（从 TF/正运动学读取），X 是待求手眼矩阵；官方文档普遍强调，平移与旋转需分解求解（先旋转后平移，即本章 32.2 节的方程组），且最小化重投影误差的优化解优于解析解。easy_handeye 官方文档把两种构型讲得很清楚：eye-in-hand（相机装末端，X = 相机→末端）与 eye-to-hand（相机装外部固定位，X = 相机→基座），两者只需在启动时选对参数头文件，算法一致，但 motions 建议不同——eye-in-hand 要求大旋转、小平移，eye-to-hand 反之，两条经验都对应练习第 3 题"至少 17 个样本、位姿差异尽量大"的采集策略。

**easy_handeye2 的采样与求解** 采样时同时读取机器人与标签的 TF。采集多个不同旋转轴的姿态有助于约束外参。保存后先退出标定程序，再发布求解得到的静态变换，避免重复发布。

**TF2 的坐标链** 固定安装关系由 `tf2_ros::StaticTransformBroadcaster` 发布，运动目标由 `tf2_ros::TransformBroadcaster` 更新。`lookupTransform("base_link", "aruco_1", tf2::TimePointZero)` 取公共时间上的最新变换。

> 本节内容综合翻译自 OpenCV 官方文档（ArUco 模块教程）、easy_handeye / easy_handeye2 官方仓库文档、ROS 2 官方 TF2 教程（Writing/Reading Frame）与 MoveIt 官方 "Hand-Eye Calibration" 相关文档，另参考 AprilTag 项目官方文档与 The Construct 的手眼标定课程。原文均为英文，此处为中文编译，供课后巩固与进阶阅读。

## 课后练习

1. 生成4个不同的ArUco标记（DICT_6X6_250），打印并固定在物体表面。编写ROS2节点检测并输出每个标记的ID和位姿。

2. 编写节点，将ArUco标记检测到的位姿发布为TF变换，使标记坐标系在Rviz中可见。

3. 使用easy_handeye进行Eye-to-Hand手眼标定，至少采集17个样本，保存标定结果。

4. 加载手眼标定结果，编写节点发布静态TF变换，验证camera_link到base_link的变换是否正确。

5. 编写完整的坐标变换节点：检测ArUco标记 → 查询TF变换 → 输出目标在base_link坐标系下的位姿。

---

## 仿真结合实例（当前仓库）：相机坐标系到机械臂基座的标定接口

### 目标与知识点对应

先确认 Gazebo 中的相机与底盘变换，再用固定相机和腕部标签求 xArm 外参。

### 运行步骤

**x86 终端 1**

```bash
vision ros2 launch robot_sim_demo gazebo2.launch.py gui:=true rviz:=false drive:=false gz_partition:=vision30
```

**COM260 终端 1**

```bash
ros2 run tf2_ros tf2_echo base_link camera_link
```

停止查询与 Gazebo，按 32.3.2 节启动 xArm、采集 17 组姿态并求解。

### 观察结果与边界

底盘相机的静态变换只用于验证 TF 接口。机械臂的基座与相机安装位置不同，应使用本次标定结果。

### 源码

[aruco_detector.cpp](../src_k3_com260_kit/tag_pose_cpp/src/aruco_detector.cpp) · [sample_poses.cpp](../src_k3_com260_kit/handeye_motion_cpp/src/sample_poses.cpp)

学习材料：
- OpenCV 官方文档 —— ArUco 模块教程：https://docs.opencv.org/
- AprilTag 官方项目文档：https://april.eecs.umich.edu/
- easy_handeye / easy_handeye2 官方仓库：https://github.com/ros4hri/easy_handeye2 、https://github.com/ffrisi/easy_handeye_ros
- ROS 2 官方 TF2 教程：https://docs.ros.org/
- The Construct / Robotics Back-End —— 手眼标定课程：https://www.theconstructsim.com/ 、https://roboticsbackend.com/
