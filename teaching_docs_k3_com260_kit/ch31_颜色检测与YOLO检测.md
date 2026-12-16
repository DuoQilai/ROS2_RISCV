# 第31章 颜色检测与YOLO检测

> **课程**：ROS 2 C++17 编程（COM260 Kit / Humble）
>
> **章节**：第31章
>
> **课时**：2 课时（90 分钟）
>
> **教学方式**：讲授 + 演示

---

在[公共环境](../lab_manuals_k3_com260_kit/ch00_common_setup.md#ch31)完成本章准备。每开一个终端，先按[新终端说明](../lab_manuals_k3_com260_kit/ch00_common_setup.md#ch30)加载板端环境或定义 `vision`。每个长时间运行的命令各占一个终端。换示例前按 Ctrl+C 停止上一组节点。

## 学习目标

本章学习目标包括：理解HSV颜色空间及其应用，掌握基于颜色阈值的物体检测方法，学会集成YOLOv8进行目标检测，掌握将检测结果发布为ROS2消息的方法。

## 31.1 颜色空间与HSV

### 31.1.1 RGB与HSV颜色空间

RGB（Red-Green-Blue）是最常用的颜色表示方式，但受光照影响大，不适合做颜色检测。

HSV（Hue, Saturation, Value）将颜色分解为色调、饱和度和明度三个维度，更符合人类对颜色的感知，对光照变化不敏感。

在 HSV 模型中，**H（Hue，色调）**的取值范围为 0-180°（OpenCV 中归一化为 0-180），其中红色对应 0~10 与 160~180 两段区间，橙色为 11~25，黄色为 26~34，绿色为 35~77，蓝色为 100~124，紫色为 125~155；**S（Saturation，饱和度）**的取值范围为 0-255，取值越大颜色越纯；**V（Value，明度）**的取值范围同样为 0-255，取值越大越亮。

### 31.1.2 颜色阈值表

| 颜色 | Hmin | Hmax | Smin | Smax | Vmin | Vmax |
|:----:|:----:|:----:|:----:|:----:|:----:|:----:|
| 红色1 | 0 | 10 | 43 | 255 | 46 | 255 |
| 红色2 | 156 | 180 | 43 | 255 | 46 | 255 |
| 橙色 | 11 | 25 | 43 | 255 | 46 | 255 |
| 黄色 | 26 | 34 | 43 | 255 | 46 | 255 |
| 绿色 | 35 | 77 | 43 | 255 | 46 | 255 |
| 青色 | 78 | 99 | 43 | 255 | 46 | 255 |
| 蓝色 | 100 | 124 | 43 | 255 | 46 | 255 |
| 紫色 | 125 | 155 | 43 | 255 | 46 | 255 |

### 31.1.3 颜色阈值获取工具

先让三个通道覆盖全部取值，再逐步缩小范围。OpenCV 的 8 位 HSV 图像中，H 的取值为 0～179，S 和 V 的取值为 0～255。把 H 上限设为 180 可以包含所有色调。

**COM260 终端 1**

```bash
ros2 run vision_camera_cpp sim_camera --ros-args -p scene:=shapes
```

**COM260 终端 2**

```bash
ros2 run color_detection_cpp color_detector --ros-args \
  -p h_min:=0 -p h_max:=180 -p s_min:=0 -p v_min:=0
```

**x86 终端 1**

```bash
vision ros2 run rqt_image_view rqt_image_view /color_preview
```

窗口从左到右依次显示原图、二值掩膜和用掩膜提取的彩色区域。白色表示保留，黑色表示去除。开始时掩膜为全白，右图与左图相同。

**x86 终端 2**

```bash
vision ros2 run rqt_reconfigure rqt_reconfigure
```

在参数面板选择 `color_detector`，将 S 和 V 的下限调到 50，保持上限为 255。将 H 的范围调到 35～85，观察绿色矩形。接着先调高上限，再调高下限，将 H 的范围改为 100～124，观察蓝色正方形。也可以在 COM260 终端 3 执行相同的调整。

```bash
ros2 param set /color_detector s_min 50
ros2 param set /color_detector v_min 50
ros2 param set /color_detector h_min 35
ros2 param set /color_detector h_max 85
```

观察绿色区域后，再执行以下命令。用 `ros2 param dump` 读出并记录 H、S、V 的上下限。

```bash
ros2 param set /color_detector h_max 124
ros2 param set /color_detector h_min 100
ros2 param dump /color_detector
```

![原图、HSV 掩膜与过滤结果](../lab_manuals_k3_com260_kit/images/ch31/hsv-tools.png)

[原图、HSV 掩膜与过滤结果动图（GIF）](../lab_manuals_k3_com260_kit/images/ch31/hsv-tools.gif) · [观看视频（MP4）](../lab_manuals_k3_com260_kit/images/ch31/hsv-tools.mp4)

将图像窗口切换到 `/detection/color_result`，分别观察两组阈值下的目标框。结束时先关闭图像和参数窗口，再按 Ctrl+C 停止检测节点和相机。

![绿色目标](../lab_manuals_k3_com260_kit/images/ch31/green.png)

[绿色目标动图（GIF）](../lab_manuals_k3_com260_kit/images/ch31/green.gif) · [观看视频（MP4）](../lab_manuals_k3_com260_kit/images/ch31/green.mp4)

![调整色调后的蓝色目标](../lab_manuals_k3_com260_kit/images/ch31/blue.png)

[调整色调后的蓝色目标动图（GIF）](../lab_manuals_k3_com260_kit/images/ch31/blue.gif) · [观看视频（MP4）](../lab_manuals_k3_com260_kit/images/ch31/blue.mp4)

### 31.1.4 官方要点——OpenCV 官方 AKA 颜色空间与 inRange 文档

> 本节内容综合翻译自 OpenCV 官方文档（颜色空间转换与 inRange 教程）、Ultralytics YOLO 官方文档（YOLOv8 快速入门与推理 API）、ROS 2 vision_msgs 官方消息定义与 image_tools/demo_nodes_cpp 官方示例，另参考 The Construct 的 ROS 2 视觉课程与 Robotics Back-End 的目标检测实战教程。原文均为英文，此处为中文编译，供课后巩固与进阶阅读。

使用 `cv::cvtColor(image, hsv, cv::COLOR_BGR2HSV)` 将 BGR 转为 HSV，再调用 `cv::inRange` 生成掩膜。红色跨越色调起点，需要将两段掩膜按位或。用开运算去除小噪点，用闭运算填补小孔。

## 31.2 颜色分割与检测

### 31.2.1 颜色检测节点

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

**COM260 终端 1**

```bash
ros2 run vision_camera_cpp sim_camera --ros-args -p scene:=shapes
```

**COM260 终端 2**

```bash
ros2 run color_detection_cpp color_detector --ros-args -p h_max:=77 -p s_min:=43 -p v_min:=46
```

**x86 终端 1**

```bash
vision ros2 run rqt_image_view rqt_image_view /color_mask
```

像素满足阈值时掩膜为白色，其余为黑色。切换到 `/detection/color_result` 查看外接框。

![绿色区域掩膜](../lab_manuals_k3_com260_kit/images/ch31/mask.png)

[绿色区域掩膜动图（GIF）](../lab_manuals_k3_com260_kit/images/ch31/mask.gif) · [观看视频（MP4）](../lab_manuals_k3_com260_kit/images/ch31/mask.mp4)

### 31.2.2 多颜色检测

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

**COM260 终端 1**

```bash
ros2 run vision_camera_cpp sim_camera --ros-args -p scene:=shapes
```

**COM260 终端 2**

```bash
ros2 run color_detection_cpp color_shape_detector --ros-args -p multi_color:=true
```

**x86 终端 1**

```bash
vision ros2 run rqt_image_view rqt_image_view /detection/color_shape
```

![多颜色分割](../lab_manuals_k3_com260_kit/images/ch31/multi.png)

[多颜色分割动图（GIF）](../lab_manuals_k3_com260_kit/images/ch31/multi.gif) · [观看视频（MP4）](../lab_manuals_k3_com260_kit/images/ch31/multi.mp4)

## 31.3 YOLOv8目标检测集成

### 31.3.1 YOLOv8模型架构

YOLO（You Only Look Once）是单阶段目标检测的标杆算法，v8版本进一步优化了速度和精度：

```
网络结构:
  Backbone (C2f模块) → 多尺度特征图
  Head (解耦检测头)  → 分类 + 回归分支

输出张量:
  [batch, 84, 8400]
    │      │    └─ 预测框数 (640/8)^2 * 3 ≈ 8400
    │      └─ 4 (bbox) + 80 (COCO类别)
    └─ 批次大小
```

### 31.3.2 安装依赖

参照[第 31 章环境](../lab_manuals_k3_com260_kit/ch00_common_setup.md#ch31)在 COM260 解包依赖，在 x86 宿主机的独立环境安装模型导出工具。

```bash
mkdir -p ~/ros2_course_com260_ch30_ch32_deps
cd ~/ros2_course_com260_ch30_ch32_deps
python3 -m venv export
export/bin/pip install torch torchvision --index-url https://download.pytorch.org/whl/cpu
export/bin/pip install --prefer-binary 'ultralytics==8.3.230' 'onnx==1.19.1' onnxslim onnxruntime 'numpy<2.3'
```

### 31.3.3 YOLOv8模型导出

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

### 31.3.4 ROS2 YOLOv8检测节点

板端使用 OpenCV DNN 加载 YOLOv8n，备选后端为 ONNX Runtime。两者读取同一份权重，使用相同的预处理、输出解析和消息格式。将模型接口保存为 `model.hpp`。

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

**COM260 终端 1**

```bash
ros2 run vision_camera_cpp sim_camera --ros-args -p scene:=objects
```

**COM260 终端 2**

```bash
ros2 run yolo_detection_cpp yolo_detector
```

**x86 终端 1**

```bash
vision ros2 run rqt_image_view rqt_image_view /yolo/annotated
```

图像中的类别号采用 COCO 顺序，例如 0 表示行人，5 表示公交车。比较两帧中的检测框与相机画面。

![YOLOv8n 目标框](../lab_manuals_k3_com260_kit/images/ch31/yolo.png)

[YOLOv8n 目标框动图（GIF）](../lab_manuals_k3_com260_kit/images/ch31/yolo.gif) · [观看视频（MP4）](../lab_manuals_k3_com260_kit/images/ch31/yolo.mp4)

### 31.3.5 YOLO检测结果后处理

每个候选框对应中心坐标、宽高和 80 个类别分数。按最高分筛选，把框映射回原图，按类别做非极大值抑制。

```cpp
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
```

保持相机与显示窗口运行，在 COM260 终端 2 停止原检测节点，切换到 ONNX Runtime。比较两种后端的 `detections` 和 `time`。在本章使用的板端环境中，ONNX Runtime 1.23.2 和 libonnx 1.20.0 在加载模型时会重复注册算子，终端可能连续显示 `already registered`。等待首帧推理完成，确认 `/yolo/detections` 持续更新，并与 OpenCV DNN 的类别和检测框对照。

```bash
ros2 run yolo_detection_cpp yolo_detector --ros-args -p use_onnxruntime:=true
```

![ONNX Runtime 推理](../lab_manuals_k3_com260_kit/images/ch31/yolo-ort.png)

[ONNX Runtime 推理动图（GIF）](../lab_manuals_k3_com260_kit/images/ch31/yolo-ort.gif) · [观看视频（MP4）](../lab_manuals_k3_com260_kit/images/ch31/yolo-ort.mp4)

### 31.3.6 官方要点——Ultralytics YOLO 官方文档：模型、推理与部署

YOLOv8n 的预训练权重可导出为 ONNX。运行时必须匹配导出时的图像尺寸、RGB 顺序和归一化方式。推理时间随模型、后端及处理器负载变化。

## 31.4 检测结果发布为ROS2消息

### 31.4.1 使用vision_msgs

ROS2中标准的目标检测消息定义在vision_msgs功能包中：

```bash
ros2 interface show vision_msgs/msg/Detection2DArray
ros2 topic echo --once /yolo/detections vision_msgs/msg/Detection2DArray
```

发布时沿用图像头，在每个检测框内填入类别、置信度和边界。

```cpp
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
```

### 31.4.2 自定义检测消息

也可以定义自己的检测消息：

```text
# msg/DetectionResult.msg
std_msgs/Header header
string[] class_names
float32[] scores
float32[] x_min
float32[] y_min
float32[] x_max
float32[] y_max
```

若使用自定义消息，先在接口包生成 `DetectionResult`，再将每个框写入同一下标的数组。下面是发布回调中的字段转换，课程节点直接使用 `vision_msgs`。

```cpp
out.header = msg.header;
for (const auto &d : msg.detections) {
  if (d.results.empty()) continue;
  const auto &h = d.results.front().hypothesis;
  const auto &p = d.bbox.center.position;
  out.class_names.push_back(labels.at(std::stoi(h.class_id)));
  out.scores.push_back(h.score);
  out.x_min.push_back(p.x - d.bbox.size_x / 2);
  out.y_min.push_back(p.y - d.bbox.size_y / 2);
  out.x_max.push_back(p.x + d.bbox.size_x / 2);
  out.y_max.push_back(p.y + d.bbox.size_y / 2);
}
publisher->publish(out);
```

### 31.4.3 目标检测与跟踪

按类别缓存最近一次检测框。每到一帧，未更新的计数加 1，超过 10 帧后移除。这种方法不能区分多个同类目标。

```cpp
for (auto &[id, track] : tracks) ++track.lost;
for (const auto &d : msg->detections) {
  if (d.results.empty()) continue;
  const auto &id = d.results.front().hypothesis.class_id;
  tracks[id] = {d.bbox, 0};
}
for (auto it = tracks.begin(); it != tracks.end(); )
  if (it->second.lost > 10) it = tracks.erase(it);
  else ++it;
```

### 31.4.4 发布目标位姿

```cpp
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <map>

using Detections = vision_msgs::msg::Detection2DArray;
using Pose = geometry_msgs::msg::PoseStamped;

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("detection_to_pose");
  auto pub = node->create_publisher<Pose>("/target_pose", 10);
  struct Track { vision_msgs::msg::BoundingBox2D box; int lost; };
  std::map<std::string, Track> tracks;
  auto sub = node->create_subscription<Detections>("/yolo/detections", 10,
    [&](Detections::ConstSharedPtr msg) {
      for (auto &[id, track] : tracks) ++track.lost;
      for (const auto &d : msg->detections) {
        if (d.results.empty()) continue;
        const auto &id = d.results.front().hypothesis.class_id;
        tracks[id] = {d.bbox, 0};
        auto center = d.bbox.center.position;
        Pose pose;
        pose.header = msg->header;
        auto &p = pose.pose.position;
        p.z = 0.5;
        p.x = (center.x - 320) * p.z / 600;
        p.y = (center.y - 240) * p.z / 600;
        pose.pose.orientation.w = 1;
        pub->publish(pose);
        RCLCPP_INFO(node->get_logger(), "%s (%.3f,%.3f,%.3f)", id.c_str(), p.x, p.y, p.z);
      }
      for (auto it = tracks.begin(); it != tracks.end(); )
        if (it->second.lost > 10) it = tracks.erase(it);
        else ++it;
      RCLCPP_INFO(node->get_logger(), "tracked classes=%zu", tracks.size());
    });
  rclcpp::spin(node);
  rclcpp::shutdown();
}
```

保持检测节点运行，在 COM260 另开两个终端。示例沿用 0.5 m 假定深度和 600 像素焦距，先把框中心反投影到相机坐标系。这里的三维坐标只用于理解投影关系。

**COM260 终端 3**

```bash
ros2 run yolo_detection_cpp detection_to_pose
```

**COM260 终端 4**

```bash
ros2 topic echo --once /target_pose geometry_msgs/msg/PoseStamped
```

### 31.4.5 官方要点——vision_msgs 官方消息结构

`vision_msgs/msg/Detection2DArray` 包含头部和检测数组。Humble 下通过 `d.results[i].hypothesis.class_id` 和 `score` 读取类别和置信度，用 `d.bbox.center.position`、`size_x`、`size_y` 读取像素坐标与尺寸。

### 31.4.6 官方要点——颜色+YOLO 融合的官方与社区实践

先从 HSV 掩膜选出绿色区域，再在外接矩形内运行 YOLO。输出坐标需加上区域左上角的偏移量。若没有绿色区域，返回空检测数组。

**COM260 终端 1**

```bash
ros2 run vision_camera_cpp sim_camera --ros-args -p scene:=objects
```

**COM260 终端 2**

```bash
ros2 run yolo_detection_cpp yolo_detector --ros-args -p use_onnxruntime:=true -p fusion:=true
```

**x86 终端 1**

```bash
vision ros2 run rqt_image_view rqt_image_view /yolo/annotated
```

![绿色区域内的目标检测](../lab_manuals_k3_com260_kit/images/ch31/yolo-roi.png)

[绿色区域内的目标检测动图（GIF）](../lab_manuals_k3_com260_kit/images/ch31/yolo-roi.gif) · [观看视频（MP4）](../lab_manuals_k3_com260_kit/images/ch31/yolo-roi.mp4)

## 课后练习

1. 使用HSV颜色空间编写程序检测红色和蓝色物体，并用不同颜色的框标注检测结果。

2. 编写ROS2节点，订阅相机图像，对图像进行颜色检测并发布检测结果mask话题。

3. 安装YOLOv8并编写ROS2检测节点，订阅相机图像，检测COCO数据集的80类物体。

4. 编写程序将YOLO检测结果（类别、置信度、边界框）发布为vision_msgs/Detection2DArray消息。

5. 结合颜色检测和YOLO检测，实现一个融合检测节点：先用颜色检测找到感兴趣区域，再用YOLO在该区域进行精确检测。

---

## 仿真结合实例（当前仓库）：用 Gazebo 相机验证颜色/YOLO 输入链路

### 目标与知识点对应

用机器人相机作为检测节点的输入。

### 运行步骤

**x86 终端 1**

```bash
vision ros2 launch robot_sim_demo gazebo2.launch.py gui:=true rviz:=false drive:=false gz_partition:=vision30
```

**COM260 终端 1**

```bash
ros2 run color_detection_cpp color_detector --ros-args -r /image_raw:=/camera/image_raw
```

**COM260 终端 2**

```bash
ros2 run yolo_detection_cpp yolo_detector --ros-args -r /image_raw:=/camera/image_raw
```

**x86 终端 2**

```bash
vision ros2 run rqt_image_view rqt_image_view /yolo/annotated
```

### 观察结果与边界

确认 `/detection/color_result` 和 `/yolo/annotated` 随输入更新。视野中没有符合阈值的目标时，检测数组可以为空。这里的类别号是模型预测。要比较边界框，请切回 31.3 节的照片场景。

![Gazebo 相机检测结果](../lab_manuals_k3_com260_kit/images/ch31/museum-yolo.png)

[Gazebo 相机检测结果动图（GIF）](../lab_manuals_k3_com260_kit/images/ch31/museum-yolo.gif) · [观看视频（MP4）](../lab_manuals_k3_com260_kit/images/ch31/museum-yolo.mp4)

### 源码

[color_detector.cpp](../src_k3_com260_kit/color_detection_cpp/src/color_detector.cpp) · [yolo_detector.cpp](../src_k3_com260_kit/yolo_detection_cpp/src/yolo_detector.cpp)

学习材料：
- OpenCV 官方文档 —— 颜色转换与 inRange 教程：https://docs.opencv.org/
- Ultralytics YOLO 官方文档 —— YOLOv8 快速入门与推理 API：https://docs.ultralytics.com/
- vision_msgs 官方消息定义：https://github.com/ros-perception/vision_msgs
- ROS 2 官方示例 —— image_tools / demo_nodes：https://docs.ros.org/
- The Construct / Robotics Back-End —— 目标检测课程：https://www.theconstructsim.com/ 、https://roboticsbackend.com/
