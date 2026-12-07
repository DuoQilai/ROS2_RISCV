# 第17章 实验指导书：MoveIt2 基础与运动学规划

## xArm FK/IK 与 MotionPlanning

### 实验目标

在 xArm6 的 MoveIt2/RViz 环境中观察规划组、正逆运动学目标和关节状态，配合本实验的 C++ 程序检查规划与执行结果。

### 运行步骤

先完成[公共环境](ch00_common_setup.md#ch26)的双端准备和构建。若 `ch26-moveit` 已在 Mock 模式运行，继续使用，不重复启动。若当前为 Gazebo 模式，先结束 COM260 客户端，在 x86 宿主机执行 `bash course_support/k3_com260_kit/scripts/x86-ch26-ch27.bash stop ch26-moveit`。若还在运行 `ch26-config`，先结束其中的程序、输入 `exit`，再在 x86 宿主机执行 `bash course_support/k3_com260_kit/scripts/x86-ch26-ch27.bash stop ch26-config`；其他章节的容器按对应步骤停止。首次运行时，在 x86 宿主机终端启动 Mock 仿真：

```bash
cd ~/ROS2_RISCV_COM260_CH26_CH27
bash course_support/k3_com260_kit/scripts/x86-ch26-ch27.bash start ch26-moveit
```

等待 RViz 显示机械臂、MotionPlanning 插件和当前关节状态，再在 COM260 终端运行：

```bash
# COM260 终端
source ~/.config/ros2-course-com260-ch26-ch27/env.bash
ros2 launch xarm_moveit_config client.launch.py \
  package:=moveit_fk_ik_lab_cpp executable:=fk_demo use_sim_time:=false
```

另开 COM260 终端查看关节反馈：

```bash
source ~/.config/ros2-course-com260-ch26-ch27/env.bash
ros2 topic echo /joint_states sensor_msgs/msg/JointState --once
```

### 观察与验收

在 RViz 中检查 `xarm` 规划组和 `gripper_centor_link` 末端。程序输出的目标、规划轨迹和机械臂实际运动应能对应；每段运动还需检查执行结果与最终关节反馈。

## 实际运行证据

记录各目标的规划结果、执行结果以及最终关节／末端反馈，区分规划轨迹和执行中的机械臂状态。观察视频时应能辨认运动起点、目标与返回 Home 的过程。

下图为 `moveit_fk_ik_lab_cpp` 中 `ik_demo` 的运动节选：末端从 `(0.3, 0.1, 0.25)` 移动到 `(0.35, 0.1, 0.25)`，两个目标的姿态均为 RPY=`(0, π/2, 0)`。

![IK 参考程序的两目标间运动](images/ch27/ik-demo.gif)

[四个参考程序的终端录制](images/ch27/fk-ik-reference.cast)。各程序的连续视频见[运行参考代码](#1721-运行参考代码-moveit_fk_ik_lab_cpp)。

> **对应理论章节**：第26章《MoveIt2基础》、第27章《MoveIt2 C++规划》  
> **实验课时**：4课时  
> **实验代码**：`src_k3_com260_kit/moveit_fk_ik_lab_cpp/`、`src_k3_com260_kit/moveit_motion_lab_cpp/`  

## 实验目标

- 掌握MoveIt2 Setup Assistant的使用方法
- 学会生成机械臂MoveIt2配置功能包
- 理解正运动学和逆运动学求解原理
- 能够使用MotionPlanning插件进行运动规划
- 掌握MoveIt C++的基本编程方法
- 学会使用MoveGroupInterface进行关节空间规划
- 实现机械臂的多目标关节运动序列
- 掌握正运动学和逆运动学两种目标设置方式

## 实验环境

- COM260：ROS 2 Humble、C++17
- x86：Humble 课程容器、MoveIt2、Mock 或 Gazebo 仿真
- xarm_description功能包
- RViz2 + MotionPlanning插件
- MoveIt2 Setup Assistant
- MoveGroupInterface、RobotState

**MoveIt 前置依赖**：运行规划程序时，保持 x86 的 `move_group`、状态发布器、控制器及 RViz 运行。本文默认使用开头启动的 Mock 模式，客户端指定 `use_sim_time:=false`，无需在此重复启动。

需要切换到 Gazebo 时，先结束 COM260 客户端，再在 x86 宿主机执行：

```bash
cd ~/ROS2_RISCV_COM260_CH26_CH27
bash course_support/k3_com260_kit/scripts/x86-ch26-ch27.bash stop ch26-moveit
bash course_support/k3_com260_kit/scripts/x86-ch26-ch27.bash start ch26-moveit gazebo:=true
```

Gazebo 模式的客户端须改为 `use_sim_time:=true`；切回 Mock 时同样先停止容器，再以 `gazebo:=false` 启动。两端使用同一 DDS 域。执行型程序完成后自然退出，交互或监控程序按其步骤退出；全部实验结束后再停止 x86 仿真。

17.1 节的 Setup Assistant 流程是自行生成配置包的可选练习。默认运行课程提供的配置；自行生成后，使用生成包实际安装的启动文件。

## 参考代码说明

[`moveit_fk_ik_lab_cpp`](../src_k3_com260_kit/moveit_fk_ik_lab_cpp/) 是 ament_cmake 包，提供以下程序：

| 程序 | 功能 |
|------|------|
| `fk_demo.cpp` | 正运动学（FK）演示：关节空间目标、夹爪开合、Home归位 |
| `ik_demo.cpp` | 逆运动学（IK）演示：末端位置与姿态目标，由MoveIt2解算并运动 |
| `fk_ik_exercise.cpp` | FK/IK综合练习参考实现 |
| `rectangle_exercise.cpp` | 笛卡尔路径矩形轨迹规划练习参考实现 |

在 COM260 构建本章程序：

```bash
cd ~/ROS2_RISCV_COM260_CH26_CH27
bash setup_course_k3_com260_kit.sh --build-ch26
bash setup_course_k3_com260_kit.sh --build-ch27
source ~/.config/ros2-course-com260-ch26-ch27/env.bash
```

## 17.1 MoveIt2 配置与基础规划

### 17.1.1 安装MoveIt2

按公共环境准备 COM260 的 C++ 依赖和 x86 课程容器。先结束开头的 COM260 客户端，再在 x86 宿主机停止课程仿真、启动供配置助手使用的空工作容器：

```bash
cd ~/ROS2_RISCV_COM260_CH26_CH27
bash course_support/k3_com260_kit/scripts/x86-ch26-ch27.bash stop ch26-moveit
bash course_support/k3_com260_kit/scripts/x86-ch26-ch27.bash start-workspace ch26-config
bash course_support/k3_com260_kit/scripts/x86-ch26-ch27.bash exec ch26-config bash
```

若从本节开始且 `ch26-config` 已在运行，直接执行最后一条 `exec` 命令进入，不重复启动。在该容器终端检查包列表：

```bash
ros2 pkg list | grep moveit
ros2 pkg prefix moveit_setup_assistant
```

### 17.1.2 准备机械臂模型

在上述 x86 容器终端查看课程的 xArm 描述：

```bash
ros2 pkg prefix xarm_description
ls "$(ros2 pkg prefix xarm_description)/share/xarm_description/urdf/"
```

`arm.urdf.xacro` 定义机械臂宏，配置助手使用 `xarm_moveit_config` 包内的 `xarm_setup.urdf.xacro` 入口。在 x86 容器终端展开模型并检查：

```bash
mkdir -p /workspace/student_moveit_ws/src
xacro "$(ros2 pkg prefix xarm_moveit_config)/share/xarm_moveit_config/urdf/xarm_setup.urdf.xacro" \
  > /tmp/xarm_setup.urdf
check_urdf /tmp/xarm_setup.urdf
```

模型使用 `arm_1_joint`～`arm_6_joint` 六个机械臂关节和两个手爪关节。配置和程序中的名称须与 URDF 一致。

### 17.1.3 启动Setup Assistant

在 x86 宿主机另开终端，进入同一个容器并启动配置助手：

```bash
cd ~/ROS2_RISCV_COM260_CH26_CH27
bash course_support/k3_com260_kit/scripts/x86-ch26-ch27.bash exec ch26-config \
  ros2 launch moveit_setup_assistant setup_assistant.launch.py
```

### 17.1.4 配置流程

#### 创建新配置

- 点击“Create New MoveIt Configuration Package”。
- 点击“Browse”，选择 `/workspace/install/xarm_moveit_config/share/xarm_moveit_config/urdf/xarm_setup.urdf.xacro`。
- 点击“Load Files”。

#### 生成自碰撞矩阵

- 点击左侧“Self-Collisions”。
- 保持采样密度10000。
- 点击“Generate Collision Matrix”。
- 查看生成的免检碰撞对。

#### 添加虚拟关节

- 点击“Virtual Joints”。
- 添加虚拟关节 `xarm_virtual_joint`，类型为 `fixed`。
- Parent Frame 为 `world`，Child Link 为 `base_link`。

#### 创建规划组

- 点击“Planning Groups”→“Add Group”。
- 创建机械臂组，Group Name 为 `xarm`；Kinematic Solver 选择 `kdl_kinematics_plugin/KDLKinematicsPlugin`，规划器下拉框选择 `RRTConnect`。在运动链配置页将 Base Link 设为 `base_link`、Tip Link 设为 `gripper_centor_link`，添加并保存。这条链包含 `arm_1_joint`～`arm_6_joint` 六个活动关节，末端通过固定关节连接。
- 创建手爪组，Group Name 为 `gripper`，加入 `gripper_1_joint`、`gripper_2_joint`。手爪使用关节目标，Kinematic Solver 选择 `None`；两个并列指爪不构成 KDL 求解器所需的串联链。

#### 添加预设位姿

- 点击“Robot Poses”。
- 添加 `Home` 位姿，Group 为 `xarm`，六个关节值均为0。
- 添加 `vertical` 位姿，六个关节值依次为 `[0,-1.57,0,-1.57,0,0]`。

#### 添加末端执行器

- 点击“End Effectors”。
- Name 为 `gripper`，End Effector Group 为 `gripper`。
- Parent Link 为 `arm_6_link`，即两指关节的父连杆；Parent Group 为 `xarm`。

#### 配置被动关节

- 点击“Passive Joints”。
- 确认没有需要设为被动的关节。

#### 配置控制接口和控制器

- 点击“ros2_control URDF Modifications”。Command Interfaces 选择 `position`，State Interfaces 选择 `position` 和 `velocity`，点击“Add interfaces”。确认接口包含六个机械臂关节和两个手爪关节；生成的硬件插件为 `mock_components/GenericSystem`。
- 点击“ROS 2 Controllers”，再点击为每个规划组自动添加 `JointTrajectoryController` 的按钮。检查 `xarm_controller` 控制 `arm_1_joint`～`arm_6_joint`，`gripper_controller` 控制 `gripper_1_joint`、`gripper_2_joint`；两者类型均为 `joint_trajectory_controller/JointTrajectoryController`。
- 点击“MoveIt Controllers”，再点击为每个规划组自动添加 `FollowJointTrajectory` 的按钮。分别编辑 `xarm_controller` 和 `gripper_controller`，确认 Type 为 `FollowJointTrajectory`、Action Namespace 为 `follow_joint_trajectory`、Default 为 `true`，然后保存。名称和关节列表须与 ROS 2 Controllers 页一致。

重新打开已有配置时，生成前再次进入“ros2_control URDF Modifications”并点击“Add interfaces”；生成后确认 `ros2_controllers.yaml` 中两个控制器的 `command_interfaces` 均为 `[position]`、`state_interfaces` 均为 `[position, velocity]`。

#### 生成配置包

- 点击“Launch Files”，保留默认勾选项，尤其是 Robot State Publisher、RViz、MoveGroup、Static TF、Spawn Controllers 和 Demo；`demo.launch.py` 依赖这些启动文件。
- 点击“Author Information”，填写自己的姓名和邮箱。
- 点击“Configuration Files”。
- 输出目录选择 `/workspace/student_moveit_ws/src/my_xarm_moveit_config`。
- 确认文件列表包含 `config/xarm.urdf.xacro`、`config/xarm.ros2_control.xacro`、`config/initial_positions.yaml`、`config/ros2_controllers.yaml` 和 `config/moveit_controllers.yaml`，并保留勾选。两个控制器配置文件分别供 ros2_control 和 MoveIt 使用。
- 点击“Generate Package”，保存配置包，然后关闭配置助手窗口。

### 17.1.5 编译配置包

在 x86 容器终端执行：

```bash
cd /workspace/student_moveit_ws
colcon build --packages-select my_xarm_moveit_config
source install/setup.bash
```

### 17.1.6 启动MoveIt2演示

继续使用 17.1.1 启动的 `ch26-config`，不另启容器。在刚才编译配置包的容器终端运行生成的演示包：

```bash
source /workspace/student_moveit_ws/install/setup.bash
ros2 launch my_xarm_moveit_config demo.launch.py
```

RViz 中可以查看生成配置包的 `xarm` 规划组及机械臂模型。下面的界面显示 Home 目标执行完成后的状态。

![生成配置包的 Home 执行界面](images/ch26/student-config-demo.png)

[生成配置包的演示录像](images/ch26/student-config-demo.mp4)。

演示结束后，在该终端按 Ctrl+C，输入 `exit` 回到 x86 宿主机。停止空工作容器并恢复默认 Mock 仿真，完成后续步骤：

```bash
cd ~/ROS2_RISCV_COM260_CH26_CH27
bash course_support/k3_com260_kit/scripts/x86-ch26-ch27.bash stop ch26-config
bash course_support/k3_com260_kit/scripts/x86-ch26-ch27.bash start ch26-moveit
bash course_support/k3_com260_kit/scripts/x86-ch26-ch27.bash exec ch26-moveit ros2 control list_controllers
```

等待 RViz 显示机械臂，并确认 `joint_state_broadcaster`、`xarm_controller` 和 `gripper_controller` 均为 `active`。保持这一容器运行，后续步骤不重复启动。

### 17.1.7 配置MotionPlanning插件

在 RViz2 中：

- 确认 Displays 面板已添加 MotionPlanning 插件。
- 设置 Global Options → Fixed Frame 为 `base_link`。
- 设置 MotionPlanning → Planning Group 为 `xarm`。
- 勾选“Query Start State”和“Query Goal State”。
- 设置“Robot Description”为 `robot_description`。

灰色模型显示当前机器人状态。观察执行动作时，可关闭 Query Goal State 和 Planned Path 的模型显示，避免目标或规划动画遮挡当前机器人。

![RViz 中的当前机器人状态](images/ch26/rviz-current-state.png)

### 17.1.8 正运动学规划

1. 在 MotionPlanning 面板中，Start State 选择 `<current>`，Goal State 选择 `Home`；选择后目标模型立即更新。点击“Plan”，观察规划的绿色轨迹，再点击“Execute”执行。
2. 尝试预设位姿：Goal State 选择 `vertical`，点击“Plan & Execute”。

`vertical` 的六个关节目标依次为 `[0,-1.57,0,-1.57,0,0]`。下图中橙色模型表示目标，灰色机器人从 Home 向目标运动。

![机械臂执行 vertical 目标](images/ch26/rviz-vertical.png)

![Home 到 vertical 的原速运动](images/ch26/rviz-vertical.gif)

[vertical 目标执行录像](images/ch26/rviz-vertical.mp4)。执行完成后，检查状态显示及当前关节值，再进入下一步。

### 17.1.9 随机位姿测试

1. Goal State 选择 `random valid`。
2. 观察立即更新的目标模型。
3. 点击“Plan”。
4. 切换到 Joints 页，观察随机生成的目标关节值，界面中的角度单位为度。

![随机目标的六个关节角度](images/ch26/random-goal-joints.png)

[观看随机位姿规划录像](images/ch26/random-goal-planning.mp4)。橙色模型表示目标，轨迹动画用于预览规划路径；此步骤尚未执行轨迹，实际机械臂仍保持当前状态。

### 17.1.10 鼠标拖拽交互

- 在3D视图中拖动机械臂末端的浅蓝色圆球。
- 旋转红绿蓝圆环，改变末端姿态。
- 点击“Plan”查看逆运动学规划结果。
- 点击“Execute”执行运动。

拖动后先确认目标模型稳定，再规划和执行。若标记回弹，减小拖动距离；执行目标以界面保留的姿态为准。

![拖拽目标规划并执行后的状态](images/ch26/rviz-drag-execute.png)

[观看拖拽、规划与执行录像](images/ch26/rviz-drag-execute.mp4)。示例执行的是拖拽过程中被接受的姿态，最终鼠标落点未被采用。

### 17.1.11 逆运动学验证

在 COM260 新建服务客户端工作区和 C++ 包：

```bash
source ~/.config/ros2-course-com260-ch26-ch27/env.bash
mkdir -p ~/moveit_service_com260_ws/src
cd ~/moveit_service_com260_ws/src
ros2 pkg create moveit_service_lab_cpp --build-type ament_cmake \
  --dependencies rclcpp moveit_msgs moveit_fk_ik_lab_cpp
cd moveit_service_lab_cpp
mkdir -p include src
```

保存服务调用辅助函数为 `include/service_call.hpp`：

```cpp
#pragma once

#include <future>
#include "moveit_fk_ik_lab_cpp/runner.hpp"

template <class Service>
typename Service::Response::SharedPtr call_service(
    const rclcpp::Node::SharedPtr& node, const std::string& name,
    const std::shared_ptr<typename Service::Request>& request) {
  const auto wait = [](auto ready, const std::string& message) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
    while (!ready()) {
      moveit_lab::require(moveit_lab::running(), "Service wait interrupted");
      moveit_lab::require(std::chrono::steady_clock::now() < deadline, message);
    }
    moveit_lab::require(moveit_lab::running(), "Service wait interrupted");
  };
  auto client = node->create_client<Service>(name);
  wait([&] { return client->wait_for_service(std::chrono::milliseconds(100)); },
       "Service unavailable: " + name);
  auto future = client->async_send_request(request);
  wait([&] { return future.wait_for(std::chrono::milliseconds(100)) == std::future_status::ready; },
       "Service response timed out: " + name);
  return future.get();
}
```

创建 `src/ik_test.cpp`，目标位置为 `(0.35,0,0.4)`，四元数为 `(0,0,0,1)`，初始六关节全0。原版位置为 `(0.3,0,0.4)`；该输入在本课程 xArm 模型及关节限位下未求得解，COM260 将 x 增加 0.05 米，其余请求字段保持不变：

```cpp
#include <iomanip>
#include <moveit_msgs/srv/get_position_ik.hpp>
#include "service_call.hpp"

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "ik_test_client", [](const auto& node) {
    auto request = std::make_shared<moveit_msgs::srv::GetPositionIK::Request>();
    auto& ik = request->ik_request;
    ik.group_name = "xarm";
    ik.robot_state.joint_state.name = {"arm_1_joint", "arm_2_joint", "arm_3_joint",
                                     "arm_4_joint", "arm_5_joint", "arm_6_joint"};
    ik.robot_state.joint_state.position = {0, 0, 0, 0, 0, 0};
    ik.pose_stamped.header.frame_id = "base_link";
    ik.pose_stamped.pose.position.x = 0.35;
    ik.pose_stamped.pose.position.y = 0.0;
    ik.pose_stamped.pose.position.z = 0.4;
    ik.pose_stamped.pose.orientation.w = 1.0;
    auto result = call_service<moveit_msgs::srv::GetPositionIK>(node, "/compute_ik", request);
    moveit_lab::require(result->error_code.val == result->error_code.SUCCESS,
                        "IK failed: error_code=" + std::to_string(result->error_code.val));
    const auto& joints = result->solution.joint_state;
    moveit_lab::require(joints.name.size() == joints.position.size(), "Invalid IK joint state");
    for (std::size_t i = 0; i < joints.name.size(); ++i)
      std::cout << joints.name[i] << ": " << std::fixed << std::setprecision(4) << joints.position[i] << '\n';
  });
}
```

将包内 `CMakeLists.txt` 写为：

```cmake
cmake_minimum_required(VERSION 3.8)
project(moveit_service_lab_cpp)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(moveit_fk_ik_lab_cpp REQUIRED)
add_executable(ik_test src/ik_test.cpp)
target_compile_features(ik_test PRIVATE cxx_std_17)
target_include_directories(ik_test PRIVATE include)
ament_target_dependencies(ik_test rclcpp moveit_msgs moveit_fk_ik_lab_cpp)
install(TARGETS ik_test DESTINATION lib/${PROJECT_NAME})
ament_package()
```

编译并运行，保持 x86 演示环境运行：

```bash
source ~/.config/ros2-course-com260-ch26-ch27/env.bash
cd ~/moveit_service_com260_ws
CMAKE_BUILD_PARALLEL_LEVEL=2 python3 -m colcon build --packages-select moveit_service_lab_cpp --cmake-args \
  -DCMAKE_FIND_ROOT_PATH="$COM260_MOVEIT_ROOT" -DCMAKE_FIND_ROOT_PATH_MODE_PROGRAM=NEVER \
  -DCMAKE_FIND_ROOT_PATH_MODE_PACKAGE=BOTH -DCMAKE_FIND_ROOT_PATH_MODE_LIBRARY=BOTH \
  -DCMAKE_FIND_ROOT_PATH_MODE_INCLUDE=BOTH \
  -Dfcl_DIR="$HOME/ros2_course_com260_ch26_ch27_deps/fcl/lib/cmake/fcl" \
  -Doctomap_DIR="$COM260_MOVEIT_ROOT/opt/ros/humble/share/octomap"
source install/setup.bash
ros2 run moveit_service_lab_cpp ik_test --ros-args -p use_sim_time:=false
```

检查服务返回码及关节解。IK有解只表示末端目标存在一组关节解，不等于已执行运动。

![IK 服务返回的六关节解](images/ch26/ik-service.png)

![IK 服务调用的终端录制](images/ch26/ik-service.gif)

[观看终端录制视频](images/ch26/ik-service.mp4)；[下载原始终端录制](images/ch26/ik-service.cast)。图像和视频由本次终端录制渲染，展示求解结果，不包含机械臂运动。

### 17.1.12 正运动学验证

在同一学生包创建 `src/fk_test.cpp`：

```cpp
#include <iomanip>
#include <moveit_msgs/srv/get_position_fk.hpp>
#include "service_call.hpp"

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "fk_test_client", [](const auto& node) {
    auto request = std::make_shared<moveit_msgs::srv::GetPositionFK::Request>();
    request->header.frame_id = "base_link";
    request->fk_link_names = {"gripper_centor_link"};
    request->robot_state.joint_state.name = {"arm_1_joint", "arm_2_joint", "arm_3_joint",
                                           "arm_4_joint", "arm_5_joint", "arm_6_joint"};
    request->robot_state.joint_state.position = {0.5, -0.3, 0.2, 0, 0, 0};
    auto result = call_service<moveit_msgs::srv::GetPositionFK>(node, "/compute_fk", request);
    moveit_lab::require(result->error_code.val == result->error_code.SUCCESS && !result->pose_stamped.empty(),
                        "FK failed: error_code=" + std::to_string(result->error_code.val));
    for (const auto& pose : result->pose_stamped)
      std::cout << std::fixed << std::setprecision(4) << "末端位置: x=" << pose.pose.position.x
                << ", y=" << pose.pose.position.y << ", z=" << pose.pose.position.z << '\n';
  });
}
```

在 `CMakeLists.txt` 的 `ament_package()` 之前增加：

```cmake
add_executable(fk_test src/fk_test.cpp)
target_compile_features(fk_test PRIVATE cxx_std_17)
target_include_directories(fk_test PRIVATE include)
ament_target_dependencies(fk_test rclcpp moveit_msgs moveit_fk_ik_lab_cpp)
install(TARGETS fk_test DESTINATION lib/${PROJECT_NAME})
```

编译并运行：

```bash
source ~/.config/ros2-course-com260-ch26-ch27/env.bash
cd ~/moveit_service_com260_ws
CMAKE_BUILD_PARALLEL_LEVEL=2 python3 -m colcon build --packages-select moveit_service_lab_cpp --cmake-args \
  -DCMAKE_FIND_ROOT_PATH="$COM260_MOVEIT_ROOT" -DCMAKE_FIND_ROOT_PATH_MODE_PROGRAM=NEVER \
  -DCMAKE_FIND_ROOT_PATH_MODE_PACKAGE=BOTH -DCMAKE_FIND_ROOT_PATH_MODE_LIBRARY=BOTH \
  -DCMAKE_FIND_ROOT_PATH_MODE_INCLUDE=BOTH \
  -Dfcl_DIR="$HOME/ros2_course_com260_ch26_ch27_deps/fcl/lib/cmake/fcl" \
  -Doctomap_DIR="$COM260_MOVEIT_ROOT/opt/ros/humble/share/octomap"
source install/setup.bash
ros2 run moveit_service_lab_cpp fk_test --ros-args -p use_sim_time:=false
```

输入关节值为 `[0.5,-0.3,0.2,0,0,0]`，检查返回的 `gripper_centor_link` 位置。

### 17.1.13 使用命令行工具

Humble 课程使用 `moveit_console` 提供查询、记录和执行关节目标的交互入口。在 COM260 终端运行：

```bash
source ~/.config/ros2-course-com260-ch26-ch27/env.bash
ros2 run moveit_basics_cpp moveit_console --ros-args -p use_sim_time:=false
```

依次输入以下命令：

```text
use xarm
current
rec c
goal = c
goal[0] = 0.5
go goal
quit
```

`current` 查看当前关节值，`rec c` 记录为 `c`，复制为 `goal` 后修改第一个关节，再规划并执行。`go` 完成后检查返回的当前关节值。使用 `quit`、Ctrl+D 或 Ctrl+C 退出。

### 17.1.14 测试规划场景

添加障碍物测试避障：

1. 在 MotionPlanning → Scene Objects 面板查看场景对象。
2. 添加名为 `box` 的盒体。
3. 盒体参数如下：

```xml
<object>
  <id>box</id>
  <pose>0.3 0 0.2 0 0 0 1</pose>
  <size>0.1 0.3 0.4</size>
</object>
```

此 XML 用于说明盒体参数。Humble 操作时通过 C++ 规划场景入口发送同一组参数：

```bash
# COM260 终端
source ~/.config/ros2-course-com260-ch26-ch27/env.bash
ros2 run moveit_basics_cpp scene_objects --ros-args -p use_sim_time:=false \
  -p operation:=add -p object_id:=box -p shape:=box \
  -p 'position:=[0.3, 0.0, 0.2]' -p 'dimensions:=[0.1, 0.3, 0.4]'
```

4. 将目标设到障碍物后方，观察避障路径，再执行运动。对照 Scene Objects 中的盒体、规划轨迹和机械臂运动。

![盒体场景中执行轨迹的机械臂](images/ch26/box-plan-execute.png)

![盒体在场时的完整执行过程](images/ch26/box-plan-execute.gif)

[观看盒体场景中的规划与执行录像](images/ch26/box-plan-execute.mp4)。灰色模型显示当前机械臂，橙色模型显示目标；观察机械臂越过盒体上方并到达后方目标，最后确认界面显示 Executed。

完成观察后移除盒体，再进行下一节：

```bash
ros2 run moveit_basics_cpp scene_objects --ros-args -p use_sim_time:=false \
  -p operation:=remove -p object_id:=box
```

## 17.2 C++ 关节空间规划

### 17.2.1 运行参考代码 moveit_fk_ik_lab_cpp

保持本实验的 x86 仿真运行，在 COM260 依次执行四个参考程序，每个程序退出后再启动下一个：

```bash
source ~/.config/ros2-course-com260-ch26-ch27/env.bash
ros2 launch xarm_moveit_config client.launch.py \
  package:=moveit_fk_ik_lab_cpp executable:=fk_demo use_sim_time:=false
ros2 launch xarm_moveit_config client.launch.py \
  package:=moveit_fk_ik_lab_cpp executable:=ik_demo use_sim_time:=false
ros2 launch xarm_moveit_config client.launch.py \
  package:=moveit_fk_ik_lab_cpp executable:=fk_ik_exercise use_sim_time:=false
ros2 launch xarm_moveit_config client.launch.py \
  package:=moveit_fk_ik_lab_cpp executable:=rectangle_exercise use_sim_time:=false
```

程序输出各目标的规划和执行日志。在 RViz/Gazebo 中观察机械臂按轨迹运动，最后返回 Home。矩形规划要求完整率至少为 `0.999`，不足时不执行不完整路径。

以下画面显示 C++ 程序执行时的机械臂当前状态；规划参数由程序设置。

**`fk_demo`**：先执行两个关节目标，再张开、合拢手爪，最后返回 Home。

![FK 参考程序到达关节目标并张开手爪](images/ch27/fk-demo.png)

[观看 FK 参考程序连续视频](images/ch27/fk-demo.mp4)。

**`ik_demo`**：从 Home 依次到达 `(0.3, 0.1, 0.25)` 和 `(0.35, 0.1, 0.25)`，最后返回 Home；两个目标均使用 RPY=`(0, π/2, 0)`。

![IK 参考程序到达第二个位姿目标](images/ch27/ik-demo.png)

[观看 IK 参考程序连续视频](images/ch27/ik-demo.mp4)。

**`fk_ik_exercise.cpp` 填空练习**——先完成以下步骤，再与参考实现对照：

1. 设置末端目标位姿：位置 x=0.3、y=-0.3、z=0.3，姿态 RPY=`(0,0,-π/4)`。
2. 设置机械臂当前状态为初始状态。
3. 规划并执行运动到目标位姿。
4. 设置六关节角度目标 `[-0.9,-1.0,0.2,0.9,-0.76,1.5]` 并规划执行。
5. 使用命名目标 `Home` 回到初始位置。

![FK 与 IK 综合练习到达六关节目标](images/ch27/fk-ik-exercise.png)

[观看 FK 与 IK 综合练习连续视频](images/ch27/fk-ik-exercise.mp4)，依次观察位姿目标、关节目标和返回 Home 的过程。

**`rectangle_exercise.cpp` 填空练习**——补全第三个和第四个矩形顶点坐标，完成笛卡尔路径规划。

末端从 `(0.38, 0, 0.42)` 附近出发，在 X–Z 平面内沿宽 `0.12 m`、高 `0.20 m` 的矩形运动。检查终端中的路径完整率，执行后观察末端回到矩形起点，再返回 Home。

![矩形练习中的机械臂当前状态](images/ch27/rectangle-exercise.png)

![矩形笛卡尔路径完整运动节选](images/ch27/rectangle-exercise.gif)

[观看矩形练习连续视频](images/ch27/rectangle-exercise.mp4)。

### 17.2.2 创建实验包

在 COM260 新建学生工作区，包名使用 `my_moveit_motion_lab_cpp`，与课程参考包区分：

```bash
source ~/.config/ros2-course-com260-ch26-ch27/env.bash
mkdir -p ~/moveit_motion_com260_ws/src
cd ~/moveit_motion_com260_ws/src
ros2 pkg create my_moveit_motion_lab_cpp --build-type ament_cmake \
  --dependencies rclcpp geometry_msgs moveit_ros_planning_interface moveit_fk_ik_lab_cpp
cd my_moveit_motion_lab_cpp
mkdir -p src
```

`moveit_fk_ik_lab_cpp` 提供本实验使用的 `runner.hpp`。它管理节点和执行器，提供带返回值检查的规划／执行函数；学生包通过依赖引用该头文件。

### 17.2.3 编写基础关节空间规划程序

保存为 `src/joint_space_planner.cpp`：

```cpp
#include <moveit_fk_ik_lab_cpp/runner.hpp>

int main(int argc, char** argv)
{
  return moveit_lab::run(argc, argv, "joint_space_planner", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    const std::vector<std::vector<double>> targets{
      {0.0, 0.0, 0.0, 0.0, 0.0, 0.0},
      {0.5, -0.3, 0.2, 0.0, 0.0, 0.0},
      {-0.3, -0.8, 0.5, -0.2, 0.0, 0.0},
      {0.0, -1.2, 1.0, -0.5, 0.3, 0.0},
      {0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
    for (std::size_t i = 0; i < targets.size(); ++i) {
      moveit_lab::require(arm.setJointValueTarget(targets[i]), "Joint target is outside limits");
      moveit_lab::execute(arm, "joint sequence " + std::to_string(i + 1));
    }
    RCLCPP_INFO(node->get_logger(), "关节运动序列完成");
  });
}
```

### 17.2.4 运行关节空间规划

先将学生包的 `CMakeLists.txt` 写为只构建当前程序的版本：

```cmake
cmake_minimum_required(VERSION 3.8)
project(my_moveit_motion_lab_cpp)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_fk_ik_lab_cpp REQUIRED)
add_executable(joint_space_planner src/joint_space_planner.cpp)
target_compile_features(joint_space_planner PRIVATE cxx_std_17)
target_include_directories(joint_space_planner PRIVATE include)
ament_target_dependencies(joint_space_planner rclcpp geometry_msgs moveit_ros_planning_interface moveit_fk_ik_lab_cpp)
install(TARGETS joint_space_planner DESTINATION lib/${PROJECT_NAME})
ament_package()
```

编译并运行：

```bash
source ~/.config/ros2-course-com260-ch26-ch27/env.bash
cd ~/moveit_motion_com260_ws
CMAKE_BUILD_PARALLEL_LEVEL=2 python3 -m colcon build --packages-select my_moveit_motion_lab_cpp --cmake-args \
  -DCMAKE_FIND_ROOT_PATH="$COM260_MOVEIT_ROOT" -DCMAKE_FIND_ROOT_PATH_MODE_PROGRAM=NEVER \
  -DCMAKE_FIND_ROOT_PATH_MODE_PACKAGE=BOTH -DCMAKE_FIND_ROOT_PATH_MODE_LIBRARY=BOTH \
  -DCMAKE_FIND_ROOT_PATH_MODE_INCLUDE=BOTH \
  -Dfcl_DIR="$HOME/ros2_course_com260_ch26_ch27_deps/fcl/lib/cmake/fcl" \
  -Doctomap_DIR="$COM260_MOVEIT_ROOT/opt/ros/humble/share/octomap"
source install/setup.bash
ros2 launch xarm_moveit_config client.launch.py \
  package:=my_moveit_motion_lab_cpp executable:=joint_space_planner use_sim_time:=false
```

观察 Home、三个关节目标、Home 的顺序；每段运动应完成后再进入下一段。

![学生关节空间规划到达目标关节角](images/ch27/student-joint-space.png)

![学生关节空间规划的完整单段运动](images/ch27/student-joint-space.gif)

[观看关节空间规划运动节选](images/ch27/student-joint-space.mp4)：从 `[-0.3,-0.8,0.5,-0.2,0,0]` 移动到 `[0,-1.2,1,-0.5,0.3,0]`，保持原速。

### 17.2.5 编写逆运动学规划程序

原版四个位置在本课程 xArm 模型及关节限位下未规划成功，COM260 使用下表中的位置。姿态仍为 RPY=`(0,π/2,0)`，目标数量、顺序、容差和速度设置保持不变。坐标相对于 `base_link`，单位为米。

| 顺序 | 原版位置 (x, y, z) | COM260 位置 (x, y, z) |
|---|---|---|
| 1. 前方 | (0.3, 0, 0.4) | (0.3, 0, 0.3) |
| 2. 右侧 | (0.2, 0.25, 0.35) | (0.2, 0.15, 0.3) |
| 3. 左侧 | (0.2, -0.25, 0.35) | (0.2, -0.15, 0.3) |
| 4. 上方 | (0.2, 0, 0.5) | (0.2, 0, 0.35) |

保存为 `src/ik_planner.cpp`：

```cpp
#include <array>
#include <cmath>
#include <moveit_fk_ik_lab_cpp/runner.hpp>

int main(int argc, char** argv)
{
  return moveit_lab::run(argc, argv, "ik_planner", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    arm.setPoseReferenceFrame("base_link");
    arm.setGoalPositionTolerance(0.01);
    arm.setGoalOrientationTolerance(0.02);
    arm.setMaxVelocityScalingFactor(0.5);
    arm.setMaxAccelerationScalingFactor(0.5);
    moveit_lab::require(arm.setNamedTarget("Home"), "Home target is missing");
    moveit_lab::execute(arm, "Home");
    const std::array<std::array<double, 3>, 4> targets{{
      {0.3, 0.0, 0.3}, {0.2, 0.15, 0.3},
      {0.2, -0.15, 0.3}, {0.2, 0.0, 0.35}}};
    bool complete = true;
    for (const auto& target : targets) {
      moveit_lab::require(moveit_lab::running(), "Interrupted");
      geometry_msgs::msg::Pose pose;
      pose.position.x = target[0];
      pose.position.y = target[1];
      pose.position.z = target[2];
      pose.orientation.y = std::sqrt(0.5);  // RPY = (0, pi/2, 0).
      pose.orientation.w = std::sqrt(0.5);
      moveit_lab::require(arm.setPoseTarget(pose, "gripper_centor_link"), "Invalid pose target");
      arm.setStartStateToCurrentState();
      moveit_lab::MoveGroup::Plan plan;
      const bool planned = static_cast<bool>(arm.plan(plan));
      moveit_lab::require(moveit_lab::running(), "Planning interrupted");
      const bool executed = planned && static_cast<bool>(moveit_lab::execute_plan(arm, plan));
      complete = complete && executed;
      RCLCPP_INFO(node->get_logger(), "目标 (%.3f, %.3f, %.3f): planned=%d executed=%d",
                  target[0], target[1], target[2], planned, executed);
      for (int i = 0; i < 10; ++i) {
        moveit_lab::require(moveit_lab::running(), "Interrupted");
        rclcpp::sleep_for(std::chrono::milliseconds(100));
      }
    }
    arm.clearPoseTargets();
    moveit_lab::require(arm.setNamedTarget("Home"), "Home target is missing");
    moveit_lab::execute(arm, "Home");
    RCLCPP_INFO(node->get_logger(), "IK规划序列结束");
    moveit_lab::require(complete, "One or more IK targets failed");
  });
}
```

在 `CMakeLists.txt` 的 `ament_package()` 前添加该程序：

```cmake
add_executable(ik_planner src/ik_planner.cpp)
target_compile_features(ik_planner PRIVATE cxx_std_17)
ament_target_dependencies(ik_planner rclcpp geometry_msgs moveit_ros_planning_interface moveit_fk_ik_lab_cpp)
install(TARGETS ik_planner DESTINATION lib/${PROJECT_NAME})
```

编译后运行：

```bash
source ~/.config/ros2-course-com260-ch26-ch27/env.bash
cd ~/moveit_motion_com260_ws
CMAKE_BUILD_PARALLEL_LEVEL=2 python3 -m colcon build --packages-select my_moveit_motion_lab_cpp --cmake-args \
  -DCMAKE_FIND_ROOT_PATH="$COM260_MOVEIT_ROOT" -DCMAKE_FIND_ROOT_PATH_MODE_PROGRAM=NEVER \
  -DCMAKE_FIND_ROOT_PATH_MODE_PACKAGE=BOTH -DCMAKE_FIND_ROOT_PATH_MODE_LIBRARY=BOTH \
  -DCMAKE_FIND_ROOT_PATH_MODE_INCLUDE=BOTH \
  -Dfcl_DIR="$HOME/ros2_course_com260_ch26_ch27_deps/fcl/lib/cmake/fcl" \
  -Doctomap_DIR="$COM260_MOVEIT_ROOT/opt/ros/humble/share/octomap"
source install/setup.bash
ros2 launch xarm_moveit_config client.launch.py \
  package:=my_moveit_motion_lab_cpp executable:=ik_planner use_sim_time:=false
```

位置目标依次为前方 `(0.3,0,0.3)`、右侧 `(0.2,0.15,0.3)`、左侧 `(0.2,-0.15,0.3)`、上方 `(0.2,0,0.35)`；姿态均为 RPY=`(0,π/2,0)`。位置容差为 0.01 米，姿态各轴容差为 0.02 弧度。程序逐一记录各目标的规划和执行结果，失败后继续下一目标，每步间隔 1 秒，最后返回 Home；任一目标失败时返回非零退出码。按 Ctrl+C 可中止序列。

![学生 IK 规划程序到达第二个目标](images/ch27/student-ik-planner.png)

![从 Home 到第一个位姿目标的运动](images/ch27/student-ik-planner.gif)

[观看四目标序列完整视频](images/ch27/student-ik-planner.mp4)；[查看终端录制](images/ch27/student-ik-planner.cast)。不透明灰色机械臂显示控制器反馈的当前状态，半透明模型为规划预览。程序依次完成 Home、四个位姿目标和返回 Home。

### 17.2.6 编写带速度控制的规划程序

保存为 `src/velocity_controlled_planner.cpp`：

```cpp
#include <moveit_fk_ik_lab_cpp/runner.hpp>

int main(int argc, char** argv)
{
  return moveit_lab::run(argc, argv, "velocity_controlled_planner", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    const std::vector<double> target{0.5, -0.5, 0.3, -0.1, 0.0, 0.0};
    for (const double factor : {0.2, 0.5, 1.0}) {
      arm.setStartStateToCurrentState();
      arm.setMaxVelocityScalingFactor(factor);
      arm.setMaxAccelerationScalingFactor(factor);
      moveit_lab::require(arm.setJointValueTarget(target), "Joint target is outside limits");
      moveit_lab::MoveGroup::Plan plan;
      moveit_lab::require(arm.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS,
                          "Velocity comparison planning failed");
      const auto& points = plan.trajectory_.joint_trajectory.points;
      moveit_lab::require(!points.empty(), "Planned trajectory has no points");
      const auto& end = points.back().time_from_start;
      RCLCPP_INFO(node->get_logger(), "速度: %.1f, 加速度: %.1f, 轨迹时长: %.6fs",
                  factor, factor, end.sec + end.nanosec * 1e-9);
      moveit_lab::require(moveit_lab::execute_plan(arm, plan) == moveit::core::MoveItErrorCode::SUCCESS,
                          "Velocity comparison execution failed");
      if (factor < 1.0) {
        rclcpp::sleep_for(std::chrono::seconds(1));
        arm.setMaxVelocityScalingFactor(0.5);
        arm.setMaxAccelerationScalingFactor(0.5);
        moveit_lab::require(arm.setJointValueTarget(std::vector<double>(6, 0.0)),
                            "Home joint target is outside limits");
        moveit_lab::execute(arm, "Home");
      }
    }
    RCLCPP_INFO(node->get_logger(), "速度演示完成");
  });
}
```

速度和加速度缩放依次为 0.2、0.5、1.0，使用相同关节目标 `[0.5,-0.5,0.3,-0.1,0,0]`；前两次运动后回到 Home，最后一次停在目标。记录三次轨迹时长并对照运动速度。

![速度控制示例到达共同关节目标](images/ch27/student-velocity.png)

[观看三种速度倍率的连续比较](images/ch27/student-velocity.mp4)，按 `0.2`、`0.5`、`1.0` 的顺序观察运动，注意前两次运动后的 Home 返回段。

### 17.2.7 编写手爪控制程序

保存为 `src/gripper_controller.cpp`：

```cpp
#include <moveit_fk_ik_lab_cpp/runner.hpp>

int main(int argc, char** argv)
{
  return moveit_lab::run(argc, argv, "gripper_controller", [](const auto& node) {
    auto gripper = moveit_lab::make_group(node, "gripper");
    for (const double position : {0.65, 0.0, 0.3, 0.65}) {
      moveit_lab::require(gripper.setJointValueTarget(std::vector<double>{position, position}),
                          "Gripper target is outside limits");
      moveit_lab::execute(gripper, "gripper position " + std::to_string(position));
      RCLCPP_INFO(node->get_logger(), "手爪位置: [%.2f, %.2f]", position, position);
    }
    RCLCPP_INFO(node->get_logger(), "手爪控制演示完成");
  });
}
```

手爪按 `[0.65,0.65]`、`[0,0]`、`[0.3,0.3]`、`[0.65,0.65]` 的顺序运动，观察张开、闭合、半开和重新张开。

![手爪控制程序到达半开目标](images/ch27/student-gripper.png)

[观看手爪运动节选](images/ch27/student-gripper.mp4)：从闭合状态到半开，再重新张开。

### 17.2.8 编写完整运动序列程序

保存为 `src/complete_sequence.cpp`：

```cpp
#include <moveit_fk_ik_lab_cpp/runner.hpp>

int main(int argc, char** argv)
{
  return moveit_lab::run(argc, argv, "complete_sequence", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    auto gripper = moveit_lab::make_group(node, "gripper");
    const std::vector<double> home(6, 0.0);
    const std::vector<double> prepare{0.5, -0.8, 0.6, -0.3, 0.0, 0.0};
    const std::vector<double> grasp{0.5, -0.3, 0.2, -0.1, 0.0, 0.0};
    const std::vector<double> place{-0.3, -0.8, 0.5, -0.2, 0.0, 0.0};
    const auto move_arm = [&](const auto& joints, const char* label) {
      moveit_lab::require(arm.setJointValueTarget(joints), "Arm target is outside limits");
      moveit_lab::execute(arm, label);
    };
    const auto move_gripper = [&](double position, const char* label) {
      moveit_lab::require(gripper.setJointValueTarget(std::vector<double>{position, position}),
                          "Gripper target is outside limits");
      moveit_lab::execute(gripper, label);
    };
    move_arm(home, "Home");
    move_arm(prepare, "prepare");
    move_gripper(0.65, "open gripper");
    move_arm(grasp, "grasp");
    move_gripper(0.0, "close gripper");
    move_arm(prepare, "lift");
    move_arm(place, "place");
    move_gripper(0.65, "release");
    move_arm(home, "Home");
    RCLCPP_INFO(node->get_logger(), "序列完成");
  });
}
```

观察 Home→准备→开爪→抓取位姿→闭爪→提起位姿→放置位姿→开爪→Home 的动作顺序。本程序控制关节和手爪，不添加或附着场景物体。

![完整动作序列到达提起位姿](images/ch27/student-complete-sequence.png)

[观看完整动作序列连续视频](images/ch27/student-complete-sequence.mp4)，依次对照九段动作和返回 Home 的过程。

### 17.2.9 配置CMakeLists.txt并编译运行

写完前五个源文件后，将 `CMakeLists.txt` 替换为：

```cmake
cmake_minimum_required(VERSION 3.8)
project(my_moveit_motion_lab_cpp)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_fk_ik_lab_cpp REQUIRED)
foreach(program joint_space_planner ik_planner velocity_controlled_planner
                gripper_controller complete_sequence)
  add_executable(${program} src/${program}.cpp)
  target_compile_features(${program} PRIVATE cxx_std_17)
  ament_target_dependencies(${program}
    rclcpp geometry_msgs moveit_ros_planning_interface moveit_fk_ik_lab_cpp)
  install(TARGETS ${program} DESTINATION lib/${PROJECT_NAME})
endforeach()
ament_package()
```

在 COM260 编译并依次运行：

```bash
source ~/.config/ros2-course-com260-ch26-ch27/env.bash
cd ~/moveit_motion_com260_ws
CMAKE_BUILD_PARALLEL_LEVEL=2 python3 -m colcon build --packages-select my_moveit_motion_lab_cpp --cmake-args \
  -DCMAKE_FIND_ROOT_PATH="$COM260_MOVEIT_ROOT" -DCMAKE_FIND_ROOT_PATH_MODE_PROGRAM=NEVER \
  -DCMAKE_FIND_ROOT_PATH_MODE_PACKAGE=BOTH -DCMAKE_FIND_ROOT_PATH_MODE_LIBRARY=BOTH \
  -DCMAKE_FIND_ROOT_PATH_MODE_INCLUDE=BOTH \
  -Dfcl_DIR="$HOME/ros2_course_com260_ch26_ch27_deps/fcl/lib/cmake/fcl" \
  -Doctomap_DIR="$COM260_MOVEIT_ROOT/opt/ros/humble/share/octomap"
source install/setup.bash
ros2 launch xarm_moveit_config client.launch.py \
  package:=my_moveit_motion_lab_cpp executable:=joint_space_planner use_sim_time:=false
ros2 launch xarm_moveit_config client.launch.py \
  package:=my_moveit_motion_lab_cpp executable:=ik_planner use_sim_time:=false
ros2 launch xarm_moveit_config client.launch.py \
  package:=my_moveit_motion_lab_cpp executable:=velocity_controlled_planner use_sim_time:=false
ros2 launch xarm_moveit_config client.launch.py \
  package:=my_moveit_motion_lab_cpp executable:=gripper_controller use_sim_time:=false
ros2 launch xarm_moveit_config client.launch.py \
  package:=my_moveit_motion_lab_cpp executable:=complete_sequence use_sim_time:=false
```

每个程序退出后再运行下一个，避免两个节点同时控制同一规划组。若需中断，在运行程序的 COM260 终端按 Ctrl+C。

### 17.2.10 获取当前状态信息

保存为 `src/state_monitor.cpp`：

```cpp
#include <moveit_fk_ik_lab_cpp/runner.hpp>

int main(int argc, char** argv)
{
  return moveit_lab::run(argc, argv, "state_monitor", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    auto next = node->now() + rclcpp::Duration(2, 0);
    rclcpp::WallRate poll(20);
    while (moveit_lab::running()) {
      if (node->now() < next) {
        poll.sleep();
        continue;
      }
      next += rclcpp::Duration(2, 0);
      const auto state = arm.getCurrentState(1.0);
      moveit_lab::require(state != nullptr, "No current joint state received");
      for (int i = 1; i <= 6; ++i) {
        const std::string name = "arm_" + std::to_string(i) + "_joint";
        RCLCPP_INFO(node->get_logger(), "%s: %.4f", name.c_str(), state->getVariablePosition(name));
      }
    }
  });
}
```

在前一节 `CMakeLists.txt` 的 `foreach(program ...)` 列表末尾加入 `state_monitor`，然后编译运行：

```bash
source ~/.config/ros2-course-com260-ch26-ch27/env.bash
cd ~/moveit_motion_com260_ws
CMAKE_BUILD_PARALLEL_LEVEL=2 python3 -m colcon build --packages-select my_moveit_motion_lab_cpp --cmake-args \
  -DCMAKE_FIND_ROOT_PATH="$COM260_MOVEIT_ROOT" -DCMAKE_FIND_ROOT_PATH_MODE_PROGRAM=NEVER \
  -DCMAKE_FIND_ROOT_PATH_MODE_PACKAGE=BOTH -DCMAKE_FIND_ROOT_PATH_MODE_LIBRARY=BOTH \
  -DCMAKE_FIND_ROOT_PATH_MODE_INCLUDE=BOTH \
  -Dfcl_DIR="$HOME/ros2_course_com260_ch26_ch27_deps/fcl/lib/cmake/fcl" \
  -Doctomap_DIR="$COM260_MOVEIT_ROOT/opt/ros/humble/share/octomap"
source install/setup.bash
ros2 launch xarm_moveit_config client.launch.py \
  package:=my_moveit_motion_lab_cpp executable:=state_monitor use_sim_time:=false
```

每2秒读取并输出六个机械臂关节的实际当前值。在 RViz 执行一次运动，观察数值变化；完成后在该 COM260 终端按 Ctrl+C。

结束全部实验后，在 x86 宿主机终端关闭仿真：

```bash
cd ~/ROS2_RISCV_COM260_CH26_CH27
bash course_support/k3_com260_kit/scripts/x86-ch26-ch27.bash stop ch26-moveit
```

## 实验结果与分析

- 检查Setup Assistant生成的xArm MoveIt2配置包。
- 比较MotionPlanning插件中的正运动学与逆运动学规划方式。
- 记录IK服务的末端目标、返回码及关节解。
- 记录FK服务的关节输入及计算得到的末端位姿。
- 对照添加障碍物前后的规划路径，分析避障轨迹。
- 用MoveIt C++ API实现机械臂运动规划。
- 比较`setJointValueTarget()`关节空间控制与`setPoseTarget()`位姿目标规划。
- 比较速度／加速度缩放因子对机械臂运动速率的影响。
- 分析完整运动序列中各规划步骤的衔接。
- 对照参考代码与自行编写的程序，完成FK/IK及矩形轨迹填空练习。

## 思考题

1. MoveIt2中KDL求解器和TRAC-IK求解器有什么区别? 如何切换?
2. Self-Collision矩阵在什么场景下需要重新生成?
3. 在逆运动学求解中，如何指定求解精度和最大迭代次数?
4. 虚拟关节(Virtual Joint)的作用是什么? 在什么场景下需要使用?
5. `plan()`方法返回的plan_result中包含哪些信息? 如何获取轨迹执行时间?
6. MoveIt C++中如何设置不同的规划器(planner)? RRTConnect和RRT有什么区别?
7. 当IK求解失败时, 如何调整参数提高求解成功率?
8. 如何实现多个机械臂组件的协同运动?
