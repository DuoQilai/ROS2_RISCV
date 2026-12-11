# 第18章 实验指导书：MoveIt2 规划场景、避障与抓取放置

## xArm 规划场景与碰撞物体

### 实验目标

使用 xArm6 MoveIt2/RViz 添加碰撞物体，验证笛卡尔路径、避障规划以及 attach/detach 场景更新。

### 运行步骤

先完成[公共环境](ch00_common_setup.md#ch28)的双端准备。在 x86 宿主机终端执行；如果 `ch28-moveit` 已运行，则继续使用，不重复启动：

```bash
cd ~/ROS2_RISCV_COM260_CH28_CH29
bash course_support/k3_com260_kit/scripts/x86-ch28-ch29.bash start ch28-moveit gazebo:=true
```

在 RViz MotionPlanning 中选择 `xarm`。在 COM260 终端添加盒体障碍物，再运行路径程序：

```bash
source ~/.config/ros2-course-com260-ch28-ch29/env.bash
ros2 run moveit_basics_cpp scene_objects --ros-args -p operation:=add \
  -p object_id:=intro_box -p shape:=box -p "position:=[0.3,-0.2,0.2]" -p "dimensions:=[0.25,0.05,0.4]"
ros2 run moveit_cartesian_lab_cpp beeline_demo \
  --ros-args --params-file ~/.config/ros2-course-com260-ch28-ch29/moveit-client.yaml
ros2 topic echo /joint_states sensor_msgs/msg/JointState --once
ros2 run moveit_basics_cpp scene_objects --ros-args -p operation:=remove -p object_id:=intro_box
```

### 观察与边界

观察障碍物加入前后的规划轨迹以及 attach/detach 后的场景状态。运动须同时检查执行结果和关节反馈；物体附着后随末端移动，释放后保留在实际位置。碰撞物体由 MoveIt 规划场景管理，机械臂与夹爪反馈来自 Gazebo。

## 实际运行观察

观察 MoveIt 规划场景中的障碍物、机械臂运动及轨迹执行结果：


> **对应理论章节**：第28章《MoveIt2笛卡尔空间与避障》、第29章《抓取与放置编程》
> **实验课时**：4课时  
> **实验代码**：`src_k3_com260_kit/moveit_cartesian_lab_cpp/`、`src_k3_com260_kit/moveit_scene_cpp/`、`src_k3_com260_kit/moveit_pick_place_lab_cpp/`

![加入障碍物后的三角形路径执行](images/ch28/intro-triangle.png)

![加入障碍物后的三角形路径执行片段](images/ch28/intro-triangle.gif)

[完整录像](images/ch28/intro-triangle.mp4) · [终端记录](images/ch28/intro-triangle.cast)。GIF 为原速运动片段，完整过程见录像。

## 实验目标
- 掌握笛卡尔空间直线路径规划方法
- 学会使用`computeCartesianPath`进行连续路径规划
- 理解碰撞检测与避障原理
- 能够在规划场景中添加障碍物并验证避障效果
- 掌握PlanningSceneInterface中物体的attach和detach操作
- 实现完整的Pick-and-Place流程
- 理解规划场景中的碰撞物体管理
- 学会使用PlanningSceneInterface进行场景同步

## 实验环境
- COM260：ROS 2 Humble、C++17；x86：Humble 课程容器、Gazebo、MoveIt2
- RViz2 + MotionPlanning插件

**MoveIt 前置依赖**：若已按开头启动仿真，保持运行即可；否则在 x86 宿主机终端启动：

```bash
# x86 宿主机终端：本实验使用 Gazebo 提供关节反馈
cd ~/ROS2_RISCV_COM260_CH28_CH29
bash course_support/k3_com260_kit/scripts/x86-ch28-ch29.bash start ch28-moveit gazebo:=true
```

使用课程配置中的 `xarm` 与 `gripper` 规划组，末端为 `gripper_centor_link`。若使用自行生成的配置包，需要核对这些名称与模型一致。


## 参考代码说明

C++ 参考包均使用 ament_cmake：

| 程序 | 所在包 | 功能 |
|------|------|------|
| `beeline_demo` | `moveit_cartesian_lab_cpp` | 沿三角形顶点执行笛卡尔或逐点运动 |
| `obstacles_demo` | `moveit_scene_cpp` | 添加桌子、球体与盒体并规划避障 |
| `attach_reference` | `moveit_scene_cpp` | 附着工具，访问目标、Down、Home 后分离 |
| `pick_place_reference` | `moveit_pick_place_lab_cpp` | 接近、夹取、附着、搬运和释放 |
| `target_publisher` | `moveit_scene_cpp` | 发布 `/target_pose` 与 `/target_marker` |

Humble 使用 MoveGroupInterface 和 PlanningSceneInterface 完成参考抓放，不调用旧版 `/pickup`、`/place` Action。动作步骤及目标候选顺序见参考源码。

构建：
```bash
cd ~/ROS2_RISCV_COM260_CH28_CH29
bash setup_course_k3_com260_kit.sh --build-ch28
bash setup_course_k3_com260_kit.sh --build-ch29
source ~/.config/ros2-course-com260-ch28-ch29/env.bash
```

## 18.1 笛卡尔路径与避障

### 18.1.1 运行参考代码
启动 xArm 仿真（见前置说明）后，另开终端运行：

```bash
source ~/.config/ros2-course-com260-ch28-ch29/env.bash
ros2 run moveit_cartesian_lab_cpp beeline_demo \
  --ros-args --params-file ~/.config/ros2-course-com260-ch28-ch29/moveit-client.yaml
ros2 run moveit_scene_cpp obstacles_demo \
  --ros-args --params-file ~/.config/ros2-course-com260-ch28-ch29/moveit-client.yaml
```

参考避障程序最多尝试 5 次规划，只执行通过完整碰撞校验的轨迹；目标和障碍物保持原值。

`target_publisher` 支持参数调整：
```bash
source ~/.config/ros2-course-com260-ch28-ch29/env.bash
ros2 run moveit_scene_cpp target_publisher --ros-args \
  -p use_sim_time:=true -p rate:=20.0 -p speed:=1.5 -p target_frame:=base_link
```
在 RViz 中确认 `Target Marker`（`/target_marker`）和 `Target Pose`（`/target_pose`）已启用；若使用自己的 RViz 配置，则添加对应的 Marker 与 Pose 显示。目标发布器保持运行；完成观察后在该 COM260 终端按 Ctrl+C。

![参考避障程序的交互步骤](images/ch28/reference-obstacles.png)

![参考避障程序的交互步骤片段](images/ch28/reference-obstacles.gif)

[完整录像](images/ch28/reference-obstacles.mp4) · [终端记录](images/ch28/reference-obstacles.cast)。GIF 为原速运动片段，完整过程见录像。

![目标位姿与标记话题](images/ch28/target-publisher.png)

![目标位姿与标记话题片段](images/ch28/target-publisher.gif)

[完整录像](images/ch28/target-publisher.mp4) · [终端记录](images/ch28/target-publisher.cast)。GIF 为原速运动片段，完整过程见录像。

### 18.1.2 创建实验包
```bash
source ~/.config/ros2-course-com260-ch28-ch29/env.bash
mkdir -p ~/ch18_cartesian_com260_ws/src
cd ~/ch18_cartesian_com260_ws/src
ros2 pkg create ch18_cartesian_cpp --build-type ament_cmake \
  --dependencies moveit_cartesian_cpp moveit_scene_cpp
```

### 18.1.3 编写直线路径规划程序
创建 `ch18_cartesian_cpp/src/line_path.cpp`:
```cpp
#include <moveit_cartesian_cpp/paths.hpp>

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "line_path", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    cartesian::move(arm, cartesian::pose(0.3, 0, 0.45), "直线起点");
    auto point = arm.getCurrentPose().pose;
    std::vector<geometry_msgs::msg::Pose> points;
    point.position.z += 0.1; points.push_back(point);
    point.position.y += 0.15; points.push_back(point);
    point.position.z -= 0.1; points.push_back(point);
    point.position.y -= 0.15; points.push_back(point);
    cartesian::follow(arm, points, 0.01, 100);
  });
}
```

![学生包直线路径](images/ch28/student-line.png)

![学生包直线路径片段](images/ch28/student-line.gif)

[完整录像](images/ch28/student-line.mp4) · [终端记录](images/ch28/student-line.cast)。GIF 为原速运动片段，完整过程见录像。

### 18.1.4 编写方形路径规划程序
创建 `ch18_cartesian_cpp/src/square_path.cpp`:
```cpp
#include <moveit_cartesian_cpp/paths.hpp>

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "square_path", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    constexpr double side = 0.12;
    // COM260: translate the original square by +0.05 m along X.
    cartesian::move(arm, cartesian::pose(0.35, -side / 2, 0.35), "方形起点");
    auto point = arm.getCurrentPose().pose;
    std::vector<geometry_msgs::msg::Pose> points;
    const std::vector<std::vector<double>> corners = {
      {0, side}, {side, 0}, {0, -side}, {-side, 0}};
    for (const auto& offset : corners) {
      point.position.x += offset[0]; point.position.y += offset[1];
      for (int i = 0; i < 11; ++i) points.push_back(point);
    }
    cartesian::follow(arm, points, 0.005);
    cartesian::home(arm);
  });
}
```

COM260 将方形起点 x 从 0.30 m 调整为 0.35 m；整条路径平移，边长 0.12 m、高度 0.35 m、末端姿态及四边顺序保持不变。

![学生包方形路径](images/ch28/student-square.png)

![学生包方形路径片段](images/ch28/student-square.gif)

[完整录像](images/ch28/student-square.mp4) · [终端记录](images/ch28/student-square.cast)。GIF 为原速运动片段，完整过程见录像。

### 18.1.5 编写避障规划程序
创建 `ch18_cartesian_cpp/src/obstacle_avoidance.cpp`（参考实现：`src_k3_com260_kit/moveit_scene_cpp/src/obstacles_demo.cpp`）:
```cpp
#include <cmath>
#include <moveit_scene_cpp/scene.hpp>

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "obstacle_avoidance", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    arm.setGoalPositionTolerance(0.02); arm.setGoalOrientationTolerance(0.03);
    course_scene::Scene scene(node);
    course_scene::pause("添加桌子");
    scene.box("table", 0, 0, -0.005, {1, 1.2, 0.01});
    course_scene::pause("添加障碍物 1（圆柱）");
    scene.add(course_scene::object("obstacle1", course_scene::Primitive::CYLINDER,
      {0.3, 0.05}, cartesian::pose(0.3, 0, 0.15)));
    course_scene::pause("添加障碍物 2（方块）");
    scene.box("obstacle2", 0.3, -0.2, 0.15, {0.15, 0.05, 0.3});
    course_scene::pause("添加障碍物 3（方块）");
    scene.box("obstacle3", 0.3, 0.2, 0.15, {0.15, 0.05, 0.3});
    course_scene::pause("改变障碍物颜色");
    moveit_msgs::msg::PlanningScene colors; colors.is_diff = true;
    const std::vector<std::string> ids{"table", "obstacle1", "obstacle2"};
    for (int i = 0; i < 3; ++i) {
      moveit_msgs::msg::ObjectColor color; color.id = ids[i]; color.color.a = 1;
      color.color.r = i == 0; color.color.g = i == 1; color.color.b = i == 2;
      colors.object_colors.push_back(color);
    }
    moveit_lab::require(scene.api.applyPlanningScene(colors), "Cannot set colors");
    course_scene::pause("执行避障规划");
    auto target = cartesian::pose(0.25, -0.4, 0.25);
    target.orientation.z = -std::sin(std::acos(-1.0) / 8);
    target.orientation.w = std::cos(std::acos(-1.0) / 8);
    cartesian::move(arm, target, "避障目标");
    course_scene::pause("移除全部障碍物");
  });
}
```

![学生包避障规划](images/ch28/student-avoidance.png)

![学生包避障规划片段](images/ch28/student-avoidance.gif)

[完整录像](images/ch28/student-avoidance.mp4) · [终端记录](images/ch28/student-avoidance.cast)。GIF 为原速运动片段，完整过程见录像。

### 18.1.6 配置 CMakeLists.txt 并编译运行

将 `ch18_cartesian_cpp/CMakeLists.txt` 写为：
```cmake
cmake_minimum_required(VERSION 3.8)
project(ch18_cartesian_cpp)
find_package(ament_cmake REQUIRED)
find_package(moveit_cartesian_cpp REQUIRED)
find_package(moveit_scene_cpp REQUIRED)
foreach(program line_path square_path obstacle_avoidance)
  add_executable(${program} src/${program}.cpp)
  target_compile_features(${program} PRIVATE cxx_std_17)
  ament_target_dependencies(${program} moveit_cartesian_cpp moveit_scene_cpp)
  install(TARGETS ${program} DESTINATION lib/${PROJECT_NAME})
endforeach()
ament_package()
```

```bash
cd ~/ch18_cartesian_com260_ws
source ~/.config/ros2-course-com260-ch28-ch29/env.bash
python3 -m colcon build --packages-select ch18_cartesian_cpp --symlink-install
source install/setup.bash
ros2 run ch18_cartesian_cpp line_path \
  --ros-args --params-file ~/.config/ros2-course-com260-ch28-ch29/moveit-client.yaml
ros2 run ch18_cartesian_cpp square_path \
  --ros-args --params-file ~/.config/ros2-course-com260-ch28-ch29/moveit-client.yaml
ros2 run ch18_cartesian_cpp obstacle_avoidance \
  --ros-args --params-file ~/.config/ros2-course-com260-ch28-ch29/moveit-client.yaml
```

### 18.1.7 对比笛卡尔与非笛卡尔模式

创建 `ch18_cartesian_cpp/src/comparison.cpp`：
```cpp
#include <moveit_cartesian_cpp/paths.hpp>

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "comparison", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    // COM260: translate all comparison waypoints by +0.05 m along X.
    cartesian::move(arm, cartesian::pose(0.35, 0, 0.4), "对比起点");
    auto point = arm.getCurrentPose().pose;
    std::vector<geometry_msgs::msg::Pose> points;
    point.position.x += 0.1; point.position.y += 0.1; point.position.z -= 0.05;
    points.push_back(point);
    point.position.x -= 0.2; point.position.y -= 0.1; point.position.z += 0.1;
    points.push_back(point);
    point.position.x += 0.1; points.push_back(point);
    for (const auto& target : points) cartesian::move(arm, target, "非笛卡尔逐点运动");
    std::cout << "笛卡尔模式" << std::endl;
    cartesian::follow(arm, points);
  });
}
```

COM260 将本段起点及所有路径点沿 x 平移 0.05 m，保留相邻点之间的位移和两种规划模式的执行顺序。

在 `CMakeLists.txt` 的 `ament_package()` 前添加：

```cmake
add_executable(comparison src/comparison.cpp)
target_compile_features(comparison PRIVATE cxx_std_17)
ament_target_dependencies(comparison moveit_cartesian_cpp)
install(TARGETS comparison DESTINATION lib/${PROJECT_NAME})
```

```bash
cd ~/ch18_cartesian_com260_ws
source ~/.config/ros2-course-com260-ch28-ch29/env.bash
python3 -m colcon build --packages-select ch18_cartesian_cpp --symlink-install
source install/setup.bash
ros2 run ch18_cartesian_cpp comparison \
  --ros-args --params-file ~/.config/ros2-course-com260-ch28-ch29/moveit-client.yaml
```

![逐点规划与笛卡尔路径比较](images/ch28/student-comparison.png)

![逐点规划与笛卡尔路径比较片段](images/ch28/student-comparison.gif)

[完整录像](images/ch28/student-comparison.mp4) · [终端记录](images/ch28/student-comparison.cast)。GIF 为原速运动片段，完整过程见录像。

## 18.2 抓取与放置

### 18.2.1 运行参考代码
启动 xArm 仿真（见前置说明）后，另开终端运行：

```bash
source ~/.config/ros2-course-com260-ch28-ch29/env.bash
ros2 run moveit_scene_cpp target_publisher --ros-args -p use_sim_time:=true

```

目标发布器在此终端保持运行，结束时按 Ctrl+C。在另一个 COM260 终端依次执行，交互提示出现时按 Enter：

```bash
source ~/.config/ros2-course-com260-ch28-ch29/env.bash
ros2 run moveit_scene_cpp attach_reference \
  --ros-args --params-file ~/.config/ros2-course-com260-ch28-ch29/moveit-client.yaml
ros2 run moveit_pick_place_lab_cpp pick_place_reference \
  --ros-args --params-file ~/.config/ros2-course-com260-ch28-ch29/moveit-client.yaml
```

COM260 将参考抓放的物体及抓取点 x 从 0.47 m 调整为 0.49 m，接近点同步平移 0.02 m；沿 X 接近的 0.12 m 距离、姿态和放置候选顺序保持不变。

`pick_place_reference` 依次完成接近、抓取、提升、移动、放置和归位，终端输出各阶段执行结果；RViz 中可见物体附着与释放，Gazebo 提供机械臂和夹爪的关节反馈。

![参考工具附着、运动与分离](images/ch28/reference-attachment.png)

![参考工具附着、运动与分离片段](images/ch28/reference-attachment.gif)

[完整录像](images/ch28/reference-attachment.mp4) · [终端记录](images/ch28/reference-attachment.cast)。GIF 为原速运动片段，完整过程见录像。

![参考程序完整抓放](images/ch29/reference-grasp.png)

![参考程序完整抓放片段](images/ch29/reference-grasp.gif)

[完整录像](images/ch29/reference-grasp.mp4) · [终端记录](images/ch29/reference-grasp.cast)。GIF 为原速运动片段，完整过程见录像。

### 18.2.2 创建实验包
```bash
source ~/.config/ros2-course-com260-ch28-ch29/env.bash
mkdir -p ~/ch18_pick_place_com260_ws/src
cd ~/ch18_pick_place_com260_ws/src
ros2 pkg create ch18_pick_place_cpp --build-type ament_cmake \
  --dependencies moveit_grasp_cpp std_srvs
```

### 18.2.3 编写基础的Pick-and-Place程序

创建 `ch18_pick_place_cpp/src/pick_place_demo.cpp`：
```cpp
#include <moveit_grasp_cpp/grasp.hpp>

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "pick_place_demo", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    auto gripper = moveit_lab::make_group(node, "gripper");
    const std::vector<double> pre{0.3, -0.5, 0.5, -0.2, 0, 0};
    const std::vector<double> pick{0.3, -0.2, 0.1, 0, 0, 0};
    const std::vector<double> pre_place{-0.3, -0.5, 0.5, -0.2, 0, 0};
    const std::vector<double> place{-0.3, -0.2, 0.1, 0, 0, 0};
    auto state = arm.getCurrentState();
    moveit_lab::require(static_cast<bool>(state), "Missing joint state");
    state->setJointGroupPositions("xarm", pick); state->update();
    const auto transform = state->getGlobalLinkTransform(course_scene::tip);
    const auto center = transform * Eigen::Vector3d(0, 0, 0.02);
    const Eigen::Quaterniond orientation(transform.rotation());
    auto pose = cartesian::pose(center.x(), center.y(), center.z());
    pose.orientation.x = orientation.x(); pose.orientation.y = orientation.y();
    pose.orientation.z = orientation.z(); pose.orientation.w = orientation.w();
    course_scene::Scene scene(node);
    scene.box("table", 0, 0, -0.005, {1, 1.2, 0.01});
    scene.add(course_scene::object("target_cube", course_scene::Primitive::BOX, {0.04, 0.04, 0.04}, pose));
    scene.allow_gripper_contact("target_cube");
    const auto joints = [&](const auto& target, const std::string& label) {
      moveit_lab::require(arm.setJointValueTarget(target), "Invalid joint goal");
      moveit_lab::execute(arm, label);
    };
    cartesian::home(arm);
    grasp::fingers(gripper, 0.65);
    joints(pre, "预抓取"); joints(pick, "抓取");
    grasp::fingers(gripper, 0); scene.attach("target_cube");
    joints(pre, "移离抓取点"); joints(pre_place, "预放置"); joints(place, "放置");
    scene.detach("target_cube"); grasp::fingers(gripper, 0.65);
    cartesian::home(arm);
  });
}
```

本程序使用原关节目标数组。在当前 xArm 模型中，抓取数组对应的末端约为 `(0.08856, -0.02719, 0.78251)`，与原文物体位置 `(0.35, 0, 0.04)` 不重合，因此通过正运动学设置物体的初始位置。“移离抓取点”访问原来的 lift 数组；在该模型上这段运动并非竖直上升。物体释放时使用实际世界坐标，不删除后在指定坐标重新生成。

![按原关节目标执行抓放](images/ch29/student-joint-grasp.png)

![按原关节目标执行抓放片段](images/ch29/student-joint-grasp.gif)

[完整录像](images/ch29/student-joint-grasp.mp4) · [终端记录](images/ch29/student-joint-grasp.cast)。GIF 为原速运动片段，完整过程见录像。

### 18.2.4 编写带笛卡尔路径的抓取程序

创建 `ch18_pick_place_cpp/src/cartesian_pick_place.cpp`：
```cpp
#include <moveit_grasp_cpp/grasp.hpp>

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "cartesian_pick_place", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    auto gripper = moveit_lab::make_group(node, "gripper");
    course_scene::Scene scene(node);
    scene.box("table", 0, 0, -0.005, {1, 1.2, 0.01});
    const auto center = node->has_parameter("object_center") ?
      node->get_parameter("object_center").as_double_array() :
      node->declare_parameter("object_center", std::vector<double>{0.38, 0, 0.33});
    const auto size = node->has_parameter("object_size") ?
      node->get_parameter("object_size").as_double_array() :
      node->declare_parameter("object_size", std::vector<double>{0.04, 0.04, 0.04});
    moveit_lab::require(center.size() == 3 && size.size() == 3, "Expected three position and size values");
    // Keep the original vertical distances; move the two columns into the workspace.
    scene.box("target", center[0], center[1], center[2], size);
    scene.allow_gripper_contact("target");
    grasp::fingers(gripper, 0.65);
    cartesian::move(arm, cartesian::pose(center[0], center[1], center[2] - size[2] / 2 + 0.19), "抓取列起点");
    const auto vertical = [&](int count, double increment) {
      const auto start = arm.getCurrentPose().pose;
      std::vector<geometry_msgs::msg::Pose> points;
      for (int i = 0; i < count; ++i) {
        auto point = start; point.position.z += increment * i; points.push_back(point);
      }
      cartesian::follow(arm, points, 0.005);
      moveit_lab::require(rclcpp::sleep_for(std::chrono::seconds(1)) && moveit_lab::running(),
                          "Interrupted while settling");
    };
    vertical(20, -0.01);
    grasp::fingers(gripper, 0); scene.attach("target");
    vertical(15, 0.01);
    cartesian::move(arm, cartesian::pose(0.35, -0.2, 0.45), "放置列起点");
    vertical(18, -0.01);
    scene.detach("target"); grasp::fingers(gripper, 0.65);
    cartesian::home(arm);
  });
}
```

COM260 的抓取列起点从 `(0.30,0,0.40)` 调整为 `(0.38,0,0.50)` m；放置列起点从 `(0.20,-0.25,0.30)` 调整为 `(0.35,-0.20,0.45)` m，使下降段处于可连续执行的范围。抓取下降 0.19 m、提升 0.14 m、放置下降 0.17 m，采样数量、步长和末端姿态保持不变。物体中心由 `(0.35,0,0.04)` 调整为 `(0.38,0,0.33)` m，位于抓取末端局部 z 方向的半个物体高度处。抓取前保留目标物体并允许手爪接触，释放后使用其实际世界坐标。每段笛卡尔运动完成后等待 1 秒，再进行下一步或释放物体。

![笛卡尔接近、提起、搬运与释放](images/ch29/student-cartesian-grasp.png)

![笛卡尔接近、提起、搬运与释放片段](images/ch29/student-cartesian-grasp.gif)

[完整录像](images/ch29/student-cartesian-grasp.mp4) · [终端记录](images/ch29/student-cartesian-grasp.cast)。GIF 为原速运动片段，完整过程见录像。

![Gazebo 中的机械臂和夹爪反馈](images/ch29/student-cartesian-grasp-gazebo.png)

![Gazebo 中的机械臂和夹爪反馈片段](images/ch29/student-cartesian-grasp-gazebo.gif)

[完整录像](images/ch29/student-cartesian-grasp-gazebo.mp4)。GIF 为原速运动片段，完整过程见录像。

### 18.2.5 编写抓取放置服务端
创建 `ch18_pick_place_cpp/src/pick_place_server.cpp`:
```cpp
#include <thread>
#include <std_srvs/srv/trigger.hpp>
#include <moveit_grasp_cpp/grasp.hpp>

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "pick_place_server", [](const rclcpp::Node::SharedPtr& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    auto gripper = moveit_lab::make_group(node, "gripper");
    auto service_node = std::make_shared<rclcpp::Node>("pick_place_service");
    auto service = service_node->create_service<std_srvs::srv::Trigger>("/pick_place",
      [&](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
          std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        try {
          cartesian::home(arm); grasp::fingers(gripper, 0.65);
          for (const auto& target : std::vector<std::vector<double>>{
              {0.3, -0.5, 0.5, -0.2, 0, 0}, {0.3, -0.2, 0.1, 0, 0, 0},
              {-0.3, -0.2, 0.1, 0, 0, 0}, {0, 0, 0, 0, 0, 0}}) {
            moveit_lab::require(arm.setJointValueTarget(target), "Invalid joint goal");
            moveit_lab::execute(arm, "服务关节目标");
          }
          response->success = true; response->message = "Pick and Place succeeded";
        } catch (const std::exception& error) {
          response->success = false; response->message = error.what();
        }
      });
    std::cout << "Pick Place Server ready. Call /pick_place" << std::endl;
    while (moveit_lab::running()) {
      rclcpp::spin_some(service_node);
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
  });
}
```

服务成功表示原示例中的 Home、夹爪打开和四个关节目标执行完成。本服务示例不包含物体附着；观察完整物体搬运使用前两节程序。

![服务触发运动并返回结果](images/ch29/student-service.png)

![服务触发运动并返回结果片段](images/ch29/student-service.gif)

[完整录像](images/ch29/student-service.mp4) · [终端记录](images/ch29/student-service.cast)。GIF 为原速运动片段，完整过程见录像。

### 18.2.6 配置 CMakeLists.txt 并编译运行

将 `ch18_pick_place_cpp/CMakeLists.txt` 写为：
```cmake
cmake_minimum_required(VERSION 3.8)
project(ch18_pick_place_cpp)
find_package(ament_cmake REQUIRED)
find_package(moveit_grasp_cpp REQUIRED)
find_package(std_srvs REQUIRED)
foreach(program pick_place_demo cartesian_pick_place pick_place_server)
  add_executable(${program} src/${program}.cpp)
  target_compile_features(${program} PRIVATE cxx_std_17)
  ament_target_dependencies(${program} moveit_grasp_cpp std_srvs)
  install(TARGETS ${program} DESTINATION lib/${PROJECT_NAME})
endforeach()
ament_package()
```

```bash
cd ~/ch18_pick_place_com260_ws
source ~/.config/ros2-course-com260-ch28-ch29/env.bash
python3 -m colcon build --packages-select ch18_pick_place_cpp --symlink-install
source install/setup.bash
ros2 run ch18_pick_place_cpp pick_place_demo \
  --ros-args --params-file ~/.config/ros2-course-com260-ch28-ch29/moveit-client.yaml
ros2 run ch18_pick_place_cpp cartesian_pick_place \
  --ros-args --params-file ~/.config/ros2-course-com260-ch28-ch29/moveit-client.yaml
ros2 run ch18_pick_place_cpp pick_place_server \
  --ros-args --params-file ~/.config/ros2-course-com260-ch28-ch29/moveit-client.yaml
```

服务保持运行时，在另一个 COM260 终端调用：

```bash
source ~/.config/ros2-course-com260-ch28-ch29/env.bash
ros2 service call /pick_place std_srvs/srv/Trigger "{}"
```

等待 `success: true` 和机械臂停止后，在服务端终端按 Ctrl+C 退出。


### 18.2.7 观察附着的效果
在RViz2中:
- 抓取前：方块位于设定的初始位置，属于世界碰撞物体。
- 闭合夹爪并附着后：方块移入 `gripper_centor_link` 的附着列表，随末端运动。
- 放置并分离后：方块回到世界碰撞物体列表，位置由释放时的末端位姿决定。

![学生笛卡尔抓放中的附着、搬运与释放](images/ch29/student-cartesian-grasp.png)

![学生笛卡尔抓放中的附着、搬运与释放片段](images/ch29/student-cartesian-grasp.gif)

[完整录像](images/ch29/student-cartesian-grasp.mp4) · [终端记录](images/ch29/student-cartesian-grasp.cast)。GIF 为原速运动片段，完整过程见录像。

### 18.2.8 修改物体尺寸和位置
修改代码中的立方体尺寸和位置参数, 重新运行:
```bash
source ~/.config/ros2-course-com260-ch28-ch29/env.bash
source ~/ch18_pick_place_com260_ws/install/setup.bash
ros2 run ch18_pick_place_cpp cartesian_pick_place \
  --ros-args --params-file ~/.config/ros2-course-com260-ch28-ch29/moveit-client.yaml \
  -p "object_center:=[0.4,0.1,0.33]" -p "object_size:=[0.06,0.06,0.06]"
```

位置与尺寸可分别修改后重复运行。上面的 x、y 和尺寸与原练习相同；COM260 将原物体中心 z=0.04 m 调整为 0.33 m，使对应抓取位姿位于机械臂可达范围。程序根据物体高度同步计算抓取末端位置，保持原下降与提升距离。

![修改物体位置和尺寸后完整抓放](images/ch29/student-modified-grasp.png)

![修改物体位置和尺寸后完整抓放片段](images/ch29/student-modified-grasp.gif)

[完整录像](images/ch29/student-modified-grasp.mp4) · [终端记录](images/ch29/student-modified-grasp.cast)。GIF 为原速运动片段，完整过程见录像。

## 实验结果与分析
- 笛卡尔路径规划使得机械臂末端沿直线轨迹运动, 轨迹在RViz2中显示为直线
- 非笛卡尔模式下, 各路径点之间是关节空间的插值, 末端走曲线而非直线
- 避障规划中, 添加障碍物后MoveIt2自动生成绕行路径
- eef_step参数影响笛卡尔路径规划的精度和成功率
- AttachedCollisionObject使得物体能跟随末端执行器移动
- 抓取流程: 预抓取→下降→闭合→attach→提升→移动→下降→detach→提升
- 完整的Pick-and-Place需要协调手臂和手爪的配合运动
- 规划场景中的物体管理对碰撞检测至关重要
- 开头参考程序表列出了三角形路径、避障、工具附着和抓放入口，可与本章学生程序对照。

## 思考题
1. computeCartesianPath中的eef_step参数如何影响路径规划?
2. 在障碍物密集的环境中, 如何提高避障规划的成功率?
3. 笛卡尔路径规划失败时, 如何通过降采样或分段规划来解决问题?
4. 怎样在RViz2中实时显示末端执行器的运动轨迹?
5. attach和detach操作对碰撞检测有什么影响?
6. 如果抓取前后物体的位姿没有正确更新, 会有什么问题?
7. 如何实现多物体的连续抓取和放置?
8. 实际机器人抓取中, 如何通过力反馈确定抓取是否成功?

## 结束实验

先停止 COM260 上的目标发布器、服务和运动程序，再在 x86 宿主机终端执行：

```bash
cd ~/ROS2_RISCV_COM260_CH28_CH29
bash course_support/k3_com260_kit/scripts/x86-ch28-ch29.bash stop ch28-moveit
```
