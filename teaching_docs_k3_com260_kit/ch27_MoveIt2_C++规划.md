# 第27章 MoveIt2 C++规划

> **课程**：ROS 2 C++17 编程（COM260 Kit / Humble）  
> **章节**：第27章  
> **课时**：2 课时（90 分钟）  
> **教学方式**：讲授 + 演示  

先完成[公共环境](../lab_manuals_k3_com260_kit/ch00_common_setup.md#ch27)中的双端配置与构建。COM260 运行本章 C++ 程序，x86 运行 MoveIt、控制器和 RViz。

若第 26 章的 `ch26-moveit` 已在 Mock 模式运行，继续使用，不重复启动。若当前为 Gazebo 模式，先结束 COM260 客户端，再在 x86 宿主机执行 `bash course_support/k3_com260_kit/scripts/x86-ch26-ch27.bash stop ch26-moveit`。

若仍有 `ch26-config`，先结束其中的配置助手或演示，在其终端输入 `exit`，再在 x86 宿主机执行 `bash course_support/k3_com260_kit/scripts/x86-ch26-ch27.bash stop ch26-config`；其他章节的容器按对应步骤停止。首次启动或已停止上一容器后，在 x86 宿主机终端执行：

```bash
cd ~/ROS2_RISCV_COM260_CH26_CH27
bash course_support/k3_com260_kit/scripts/x86-ch26-ch27.bash start ch26-moveit
```

等待 RViz 显示机械臂及 `xarm` 规划组后，再运行本章程序。下列命令使用 Mock 模式的系统时钟，均指定 `use_sim_time:=false`。使用 Gazebo 时，在启动命令末尾添加 `gazebo:=true`，并将 C++ 节点的 `use_sim_time` 改为 `true`。切换前先结束 COM260 客户端，在 x86 宿主机执行 `bash course_support/k3_com260_kit/scripts/x86-ch26-ch27.bash stop ch26-moveit`，再启动所需模式。

各程序完成后自然退出；需要中断时在对应 COM260 终端按 Ctrl+C。结束本章全部操作后再关闭 x86 仿真，停止命令见本章末尾。

---

## 学习目标

本章学习目标包括：掌握 MoveIt C++ API 的核心类和用法，学会使用 MoveGroupInterface 进行运动规划，理解关节空间运动规划的方法，掌握正逆运动学求解的编程实现。

## 27.1 MoveIt C++ API概览

### 27.1.1 MoveIt C++简介

MoveIt 的 C++ 接口提供机械臂运动规划、执行、规划场景和运动学计算等功能。本章使用 `MoveGroupInterface` 向 `move_group` 发出规划与执行请求，使用 `RobotState` 直接计算正逆运动学。通过这些接口，可以实现关节空间运动规划、笛卡尔空间路径规划、规划场景与碰撞检测、物体抓取与放置和运动学求解。

### 27.1.2 核心类

**rclcpp::Node 与配置**——节点接收机器人描述、SRDF 和运动学参数，并通过执行器处理 ROS 通信：

```cpp
auto options = rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true);
auto node = std::make_shared<rclcpp::Node>("moveit_programmer", options);
```

**MoveGroupInterface**——对应一个规划组，封装目标设置、规划、执行和状态查询：

```cpp
using MoveGroup = moveit::planning_interface::MoveGroupInterface;
MoveGroup arm(node, "xarm");
arm.setPoseReferenceFrame("base_link");
arm.setEndEffectorLink("gripper_centor_link");
```

**RobotState**——表示机器人状态，包含各关节位置：

```cpp
const auto model = arm.getRobotModel();
moveit::core::RobotState state(model);
state.setToDefaultValues();
const auto* group = model->getJointModelGroup("xarm");
state.setJointGroupPositions(group, std::vector<double>{0, 0, 0, 0, 0, 0});
state.update();
```

本章完整程序通过 `moveit_fk_ik_lab_cpp/runner.hpp` 启动节点和执行器，并在返回时释放资源。`make_group` 为规划组设置有界连接等待和状态等待；`require` 在操作失败时抛出异常，由程序入口输出错误并返回非零退出码。

### 27.1.3 编程基本流程

使用 C++ API 时，依次设置当前起点、设置目标、规划轨迹、检查结果并执行：

```cpp
#include <moveit_fk_ik_lab_cpp/runner.hpp>

int main(int argc, char** argv)
{
  return moveit_lab::run(argc, argv, "basic_planner", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    arm.setStartStateToCurrentState();
    moveit_lab::require(arm.setJointValueTarget(std::vector<double>{0.5, -0.3, 0.0, 0.0, 0.0, 0.0}),
                        "Joint target is outside limits");
    moveit_lab::MoveGroup::Plan plan;
    moveit_lab::require(static_cast<bool>(arm.plan(plan)), "Planning failed");
    moveit_lab::require(static_cast<bool>(moveit_lab::execute_plan(arm, plan)), "Execution failed");
    RCLCPP_INFO(node->get_logger(), "轨迹执行完成");
  });
}
```

运行程序：

```bash
# COM260 终端
source ~/.config/ros2-course-com260-ch26-ch27/env.bash
ros2 launch xarm_moveit_config client.launch.py \
  package:=moveit_planning_cpp executable:=basic_planner use_sim_time:=false
```

在 RViz 中观察机械臂向 `[0.5,-0.3,0,0,0,0]` 运动。只有规划和执行均成功，程序才输出“轨迹执行完成”。

### 27.1.4 配置参数

通过启动文件将机器人模型和运动学配置传给 C++ 节点：

```python
Node(
    package="moveit_planning_cpp",
    executable="basic_planner",
    parameters=[
        robot_description,
        robot_description_semantic,
        robot_description_kinematics,
        {"use_sim_time": False},
    ],
    output="screen",
)
```

这里的 Python 只用于 ROS Launch。`client.launch.py` 加载模型、SRDF 和求解器参数，教学节点本身是 C++。OMPL 规划器配置由 x86 的 `move_group` 加载。

### 27.1.5 官方要点——MoveIt 官方教程的六个组件编程模型

> 本节围绕 MoveIt 2 官方教程中的应用接口、规划场景、机器人模型、目标与轨迹组织方式展开，供课后巩固与进阶阅读。

运动规划涉及应用接口、`PlanningSceneMonitor`、`RobotModel`／`RobotState`、规划请求、目标约束和轨迹显示。C++ 的 `MoveGroupInterface` 将请求交给 `move_group`；`RobotState` 保存关节状态并计算连杆变换。目标类型决定请求中使用的约束：关节目标直接指定关节值，末端位姿目标需要求解 IK，命名目标则从 SRDF 读取预设关节值。课后练习中“命名位姿与关节目标”的比较，可以分别使用 `setNamedTarget()` 和 `setJointValueTarget()` 完成。

## 27.2 MoveGroupInterface详解

### 27.2.1 创建MoveGroupInterface

```cpp
auto arm = moveit_lab::make_group(node, "xarm");
auto gripper = moveit_lab::make_group(node, "gripper");
```

`xarm` 包含六个机械臂关节，`gripper` 包含两个手爪关节；两者使用不同的轨迹控制器。

### 27.2.2 设置规划参数

```cpp
arm.setGoalPositionTolerance(0.01);       // 米
arm.setGoalOrientationTolerance(0.01);    // 弧度
arm.setPoseReferenceFrame("base_link");
arm.setEndEffectorLink("gripper_centor_link");
const auto end_effector_link = arm.getEndEffectorLink();
arm.setMaxVelocityScalingFactor(0.5);
arm.setMaxAccelerationScalingFactor(0.5);
```

### 27.2.3 设置目标

```cpp
// 方法1：关节空间目标
arm.setJointValueTarget(std::vector<double>{0.5, -0.3, 0.2, 0.0, 0.0, 0.0});

// 方法2：按关节名称设置目标
const std::map<std::string, double> joints{
  {"arm_1_joint", 0.5}, {"arm_2_joint", -0.3}, {"arm_3_joint", 0.2},
  {"arm_4_joint", 0.0}, {"arm_5_joint", 0.0}, {"arm_6_joint", 0.0}};
arm.setJointValueTarget(joints);

// 方法3：命名位姿
arm.setNamedTarget("Home");

// 方法4：末端位姿目标，RPY=(pi, 0, 0)
geometry_msgs::msg::Pose target;
target.position.x = 0.4;
target.position.y = 0.1;
target.position.z = 0.3;
target.orientation.x = 1.0;
target.orientation.w = 0.0;
arm.setPoseTarget(target, "gripper_centor_link");
```

这些是四种目标设置方式。一次规划使用最后设置的目标；要比较四种方式，应每设置一种目标就完成一次规划和执行。关节名称、规划组与命名位姿区分大小写。

### 27.2.4 规划与执行

```cpp
arm.setStartStateToCurrentState();
arm.setPlannerId("RRTConnectkConfigDefault");
arm.setPlanningTime(5.0);
moveit_lab::MoveGroup::Plan plan;
const auto planned = arm.plan(plan);
moveit_lab::require(static_cast<bool>(planned), "Planning failed");
RCLCPP_INFO(node->get_logger(), "规划成功: 轨迹点%zu, 耗时%.2fs",
            plan.trajectory_.joint_trajectory.points.size(), plan.planning_time_);
const auto executed = moveit_lab::execute_plan(arm, plan);
moveit_lab::require(static_cast<bool>(executed), "Execution failed");
```

`plan()` 返回规划错误码，轨迹保存在 `Plan::trajectory_`。笛卡尔路径覆盖率来自 `computeCartesianPath()` 的返回值，不是普通关节规划结果中的字段。

> **执行前置条件**：x86 需要运行 `move_group`、`controller_manager`、`/xarm_controller/follow_joint_trajectory` 和 `/gripper_controller/follow_joint_trajectory`。只打开 RViz 或只启动 `move_group` 不会建立完整执行链。按公共环境启动 Mock 或 Gazebo 仿真后，再运行本章节点。

### 27.2.5 获取当前状态

```cpp
const auto state = arm.getCurrentState(5.0);
moveit_lab::require(state != nullptr, "No current joint state received");
for (const auto& name : arm.getJointNames()) {
  RCLCPP_INFO(node->get_logger(), "%s: %.6f", name.c_str(), state->getVariablePosition(name));
}
const auto position = arm.getCurrentPose("gripper_centor_link").pose.position;
RCLCPP_INFO(node->get_logger(), "末端位置: (%.3f, %.3f, %.3f)",
            position.x, position.y, position.z);
```

运行四种目标及状态查询示例：

```bash
# COM260 终端
source ~/.config/ros2-course-com260-ch26-ch27/env.bash
ros2 launch xarm_moveit_config client.launch.py \
  package:=moveit_planning_cpp executable:=goal_targets use_sim_time:=false
```

对照程序输出、RViz 模型和 `/joint_states`，检查设置目标与当前反馈的区别。

![四种目标示例执行末端位姿目标后的 RViz 反馈模型](../lab_manuals_k3_com260_kit/images/ch27/goal-targets.png)

[观看四种目标依次执行的连续视频](../lab_manuals_k3_com260_kit/images/ch27/goal-targets.mp4)。程序依次使用关节列表、关节字典、`Home` 和末端位姿目标；列表与字典指定相同的关节值，因此第二次执行时模型保持在原位置。

## 27.3 关节空间运动规划

### 27.3.1 正运动学规划

正运动学规划直接指定各关节的目标角度，MoveIt2 规划一条从当前位置到目标位置的平滑轨迹。以下程序先回到 Home，再开爪、执行两个关节目标、闭爪并返回 Home：

```cpp
#include <moveit_fk_ik_lab_cpp/runner.hpp>

int main(int argc, char** argv)
{
  return moveit_lab::run(argc, argv, "joint_sequence", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    auto gripper = moveit_lab::make_group(node, "gripper");
    const auto execute = [&](auto& group, const char* label, int pause_ms) {
      group.setStartStateToCurrentState();
      moveit_lab::MoveGroup::Plan plan;
      moveit_lab::require(static_cast<bool>(group.plan(plan)), std::string("Planning failed: ") + label);
      moveit_lab::require(static_cast<bool>(moveit_lab::execute_plan(group, plan)), std::string("Execution failed: ") + label);
      RCLCPP_INFO(node->get_logger(), "%s", label);
      moveit_lab::require(rclcpp::sleep_for(std::chrono::milliseconds(pause_ms)), "Interrupted");
    };
    moveit_lab::require(arm.setNamedTarget("Home"), "Home target is missing");
    execute(arm, "Home", 1000);
    moveit_lab::require(gripper.setJointValueTarget(std::vector<double>{0.65, 0.65}), "Invalid gripper target");
    execute(gripper, "打开夹爪", 500);
    for (const auto& joints : std::vector<std::vector<double>>{
           {0.5, -0.3, 0.2, 0.0, 0.0, 0.0}, {-0.5, -0.5, 0.8, 0.0, 0.0, 0.0}}) {
      moveit_lab::require(arm.setJointValueTarget(joints), "Joint target is outside limits");
      execute(arm, "执行关节目标", 1000);
    }
    moveit_lab::require(gripper.setJointValueTarget(std::vector<double>{0.0, 0.0}), "Invalid gripper target");
    execute(gripper, "关闭夹爪", 500);
    moveit_lab::require(arm.setNamedTarget("Home"), "Home target is missing");
    execute(arm, "Home", 0);
    RCLCPP_INFO(node->get_logger(), "关节空间规划演示完成");
  });
}
```

运行程序：

```bash
# COM260 终端
source ~/.config/ros2-course-com260-ch26-ch27/env.bash
ros2 launch xarm_moveit_config client.launch.py \
  package:=moveit_planning_cpp executable:=joint_sequence use_sim_time:=false
```

观察两个关节目标 `[0.5,-0.3,0.2,0,0,0]` 与 `[-0.5,-0.5,0.8,0,0,0]` 的运动，以及手爪的开合。夹爪动作后等待 0.5 秒，前两次关节运动后等待 1 秒。

![关节序列到达第二个关节目标后的 RViz 反馈模型](../lab_manuals_k3_com260_kit/images/ch27/joint-sequence.png)

![从 Home 到第一个关节目标的完整运动](../lab_manuals_k3_com260_kit/images/ch27/joint-sequence.gif)

[观看两个关节目标的连续运动片段](../lab_manuals_k3_com260_kit/images/ch27/joint-sequence.mp4)。视频从打开手爪开始，包含两个关节目标的完整运动；GIF 为其中第一个关节目标的原速片段。

### 27.3.2 使用命名位姿

在 SRDF 中定义命名位姿后，可以直接调用。使用课程模型已有的 `Home`：

```cpp
moveit_lab::require(arm.setNamedTarget("Home"), "Home target is missing");
moveit_lab::execute(arm, "Home");
```

`vertical`、`horizontal`、`retract` 可作为其他预设位姿的名称。名称本身不包含关节角度；必须先在 SRDF 中定义该规划组的完整关节值，再调用 `setNamedTarget()`。查看 `arm.getNamedTargets()` 可以列出当前模型实际提供的命名目标。

## 27.4 逆运动学求解

### 27.4.1 设置末端位姿目标

逆运动学规划指定末端执行器的目标位姿，MoveIt2 解算出各关节角度后规划轨迹。位置容差为 0.02 米，姿态各轴容差为 0.03 弧度，速度／加速度缩放分别为 0.35／0.6。每个目标前先返回 Home。

原版三个位置在本课程 xArm 模型及关节限位下未规划成功，COM260 调整位置如下；末端姿态仍为 RPY=`(π,0,0)`，三个目标的顺序及规划参数保持不变。坐标相对于 `base_link`，单位为米。

| 顺序 | 原版位置 (x, y, z) | COM260 位置 (x, y, z) |
|---|---|---|
| 1 | (0.3, 0.1, 0.25) | (0.35, 0.15, 0.25) |
| 2 | (0.3, -0.1, 0.25) | (0.35, -0.15, 0.25) |
| 3 | (0.4, 0, 0.35) | (0.4, -0.05, 0.4) |

保存为 `pose_sequence.cpp`：

```cpp
#include <array>
#include <moveit_fk_ik_lab_cpp/runner.hpp>

int main(int argc, char** argv)
{
  return moveit_lab::run(argc, argv, "pose_sequence", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    arm.setGoalPositionTolerance(0.02);
    arm.setGoalOrientationTolerance(0.03);
    arm.setMaxAccelerationScalingFactor(0.6);
    arm.setMaxVelocityScalingFactor(0.35);
    const std::array<std::array<double, 3>, 3> targets{{
      {0.35, 0.15, 0.25}, {0.35, -0.15, 0.25}, {0.4, -0.05, 0.4}}};
    bool complete = true;
    for (const auto& target : targets) {
      arm.clearPoseTargets();
      moveit_lab::require(arm.setNamedTarget("Home"), "Home target is missing");
      moveit_lab::execute(arm, "Home");
      geometry_msgs::msg::Pose pose;
      pose.position.x = target[0];
      pose.position.y = target[1];
      pose.position.z = target[2];
      pose.orientation.x = 1.0;  // RPY = (pi, 0, 0).
      pose.orientation.w = 0.0;
      moveit_lab::require(arm.setPoseTarget(pose, "gripper_centor_link"), "Invalid pose target");
      arm.setStartStateToCurrentState();
      moveit_lab::MoveGroup::Plan plan;
      const bool planned = static_cast<bool>(arm.plan(plan));
      const bool executed = planned && static_cast<bool>(moveit_lab::execute_plan(arm, plan));
      complete = complete && executed;
      RCLCPP_INFO(node->get_logger(), "目标 (%.2f, %.2f, %.2f): planned=%d executed=%d",
                  target[0], target[1], target[2], planned, executed);
      moveit_lab::require(rclcpp::sleep_for(std::chrono::seconds(1)), "Interrupted");
    }
    moveit_lab::require(complete, "One or more pose targets failed");
    RCLCPP_INFO(node->get_logger(), "IK规划演示完成");
  });
}
```

运行程序：

```bash
# COM260 终端
source ~/.config/ros2-course-com260-ch26-ch27/env.bash
ros2 launch xarm_moveit_config client.launch.py \
  package:=moveit_planning_cpp executable:=pose_sequence use_sim_time:=false
```

三个目标依次为 `(0.35,0.15,0.25)`、`(0.35,-0.15,0.25)` 和 `(0.4,-0.05,0.4)`，姿态均为 RPY=`(π,0,0)`。观察每个目标的 `planned`、`executed` 输出和机械臂运动；有目标失败时，程序最终返回非零状态，不将失败目标记为已到达。

![机械臂到达第一个末端位姿目标](../lab_manuals_k3_com260_kit/images/ch27/pose-sequence.png)

![从 Home 到第一个末端位姿目标](../lab_manuals_k3_com260_kit/images/ch27/pose-sequence.gif)

[观看三目标序列完整视频](../lab_manuals_k3_com260_kit/images/ch27/pose-sequence.mp4)；[查看终端录制](../lab_manuals_k3_com260_kit/images/ch27/pose-sequence.cast)。每个目标前均返回 Home。视频中的不透明灰色机械臂显示实际关节反馈，半透明模型为规划预览。

### 27.4.2 直接逆运动学求解

`RobotState::setFromIK()` 直接调用运动学求解器，不经过运动规划。原版课后练习位置 `(0.3,0.1,0.2)` 在本课程模型和求解设置下未求得解，COM260 改为 `(0.4,0.2,0.2)`。姿态仍为 RPY=`(π,0,0)`，默认关节种子及 0.1 秒求解超时保持不变：

```cpp
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit_fk_ik_lab_cpp/runner.hpp>

int main(int argc, char** argv)
{
  return moveit_lab::run(argc, argv, "direct_ik", [](const auto& node) {
    robot_model_loader::RobotModelLoader loader(node, "robot_description");
    const auto model = loader.getModel();
    moveit_lab::require(model != nullptr, "Robot model is unavailable");
    const auto* group = model->getJointModelGroup("xarm");
    moveit_lab::require(group != nullptr, "xarm group is missing");
    moveit::core::RobotState state(model);
    state.setToDefaultValues();
    geometry_msgs::msg::Pose target;
    target.position.x = 0.4;
    target.position.y = 0.2;
    target.position.z = 0.2;
    target.orientation.x = 1.0;  // RPY = (pi, 0, 0).
    target.orientation.w = 0.0;
    moveit_lab::require(state.setFromIK(group, target, "gripper_centor_link", 0.1), "Direct IK failed");
    for (const auto& name : group->getVariableNames())
      RCLCPP_INFO(node->get_logger(), "%s: %.6f", name.c_str(), state.getVariablePosition(name));
    state.update();
    const auto& pose = state.getGlobalLinkTransform("gripper_centor_link");
    const auto position = pose.translation();
    const Eigen::Quaterniond orientation(pose.rotation());
    RCLCPP_INFO(node->get_logger(), "FK回代: xyz=(%.6f, %.6f, %.6f), xyzw=(%.6f, %.6f, %.6f, %.6f)",
                position.x(), position.y(), position.z(), orientation.x(), orientation.y(), orientation.z(), orientation.w());
  });
}
```

运行程序：

```bash
# COM260 终端
source ~/.config/ros2-course-com260-ch26-ch27/env.bash
ros2 launch xarm_moveit_config client.launch.py \
  package:=moveit_planning_cpp executable:=direct_ik use_sim_time:=false
```

对照 IK 返回的关节角度和 FK 回代位姿。这个程序只求解，不让机械臂运动；IK 有解不代表从当前状态到该解的路径可执行。

![直接 IK 的关节解和 FK 回代结果](../lab_manuals_k3_com260_kit/images/ch27/direct-ik.png)

![直接 IK 求解的终端录制](../lab_manuals_k3_com260_kit/images/ch27/direct-ik.gif)

[观看终端录制视频](../lab_manuals_k3_com260_kit/images/ch27/direct-ik.mp4)；[下载原始终端录制](../lab_manuals_k3_com260_kit/images/ch27/direct-ik.cast)。图像和视频由本次终端录制渲染，展示求解及正常退出过程。

### 27.4.3 正运动学求解

正运动学根据机器人模型和关节角度计算末端位姿。下面分别输出默认状态、指定关节值和当前反馈的计算结果：

```cpp
#include <moveit/robot_state/robot_state.h>
#include <moveit_fk_ik_lab_cpp/runner.hpp>

int main(int argc, char** argv)
{
  return moveit_lab::run(argc, argv, "direct_fk", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    const auto model = arm.getRobotModel();
    const auto* group = model->getJointModelGroup("xarm");
    const auto print_pose = [&](moveit::core::RobotState& state, const char* label) {
      state.update();
      const auto& transform = state.getGlobalLinkTransform("gripper_centor_link");
      const auto position = transform.translation();
      const Eigen::Quaterniond orientation(transform.rotation());
      RCLCPP_INFO(node->get_logger(), "%s: xyz=(%.6f, %.6f, %.6f), xyzw=(%.6f, %.6f, %.6f, %.6f)",
                  label, position.x(), position.y(), position.z(),
                  orientation.x(), orientation.y(), orientation.z(), orientation.w());
    };
    moveit::core::RobotState state(model);
    state.setToDefaultValues();
    print_pose(state, "默认状态");
    state.setJointGroupPositions(group, std::vector<double>{0.5, -0.3, 0.2, 0.0, 0.0, 0.0});
    print_pose(state, "给定关节目标");
    const auto current = arm.getCurrentState(5.0);
    moveit_lab::require(current != nullptr, "No current joint state received");
    print_pose(*current, "当前反馈状态");
  });
}
```

运行程序：

```bash
# COM260 终端
source ~/.config/ros2-course-com260-ch26-ch27/env.bash
ros2 launch xarm_moveit_config client.launch.py \
  package:=moveit_planning_cpp executable:=direct_fk use_sim_time:=false
```

区分“默认状态”和“当前反馈状态”：前者来自模型的默认关节值，后者来自控制器发布的 `/joint_states`。改变机械臂姿态后再次运行，观察当前反馈的末端位置及四元数。

### 27.4.4 官方要点——逆运动学官方接口的 IK 求解入口与回退

位姿规划和直接 IK 是两条不同的调用路径。`setPoseTarget()` 设置末端约束，后续规划由 `move_group` 结合运动学求解器与碰撞场景处理；`RobotState::setFromIK()` 则更新一个机器人状态。直接 IK 失败时应检查目标、坐标系、种子状态和求解器配置，不能将任意关节值当作同一位姿的替代解。课后练习中末端沿 Z 轴上升 0.1 米，需要由当前末端位姿构造新目标，再求解和规划；位姿移动过大可能触及工作空间、奇异性或碰撞约束。

### 27.4.5 官方要点——正运动学官方路径的 RobotState 查询式接口

`state.getGlobalLinkTransform("gripper_centor_link")` 返回模型坐标系到末端的 `Eigen::Isometry3d`。先把所需关节值写入 `RobotState`，再调用 `update()`；查询真实当前姿态时，要使用已同步 `/joint_states` 的当前状态。若需要其他坐标系下的位姿，再通过 TF 做坐标变换。不要把默认状态的变换当作当前机械臂的反馈。

## 27.5 完整应用示例

### 27.5.1 多目标运动规划器

依次执行 Home、关节目标 `[0.5,-0.5,0.3,0,0,0]`、Home、末端目标 `(0.4,0,0.3)`。最后一个目标的四元数为 `(0,0,0,1)`，每步后等待 0.5 秒：

```cpp
#include <algorithm>
#include <moveit_fk_ik_lab_cpp/runner.hpp>

int main(int argc, char** argv)
{
  return moveit_lab::run(argc, argv, "multi_target_planner", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    arm.setGoalPositionTolerance(0.01);
    arm.setGoalOrientationTolerance(0.01);
    const auto execute = [&](const char* label) {
      arm.setStartStateToCurrentState();
      moveit_lab::MoveGroup::Plan plan;
      moveit_lab::require(static_cast<bool>(arm.plan(plan)), std::string("Planning failed: ") + label);
      const auto& trajectory = plan.trajectory_.joint_trajectory;
      moveit_lab::require(!trajectory.points.empty(), "Planned trajectory has no points");
      const auto& end = trajectory.points.back().time_from_start;
      RCLCPP_INFO(node->get_logger(), "%s: 轨迹点=%zu, 总时长=%.6fs, 规划耗时=%.6fs",
                  label, trajectory.points.size(), end.sec + end.nanosec * 1e-9, plan.planning_time_);
      for (std::size_t j = 0; j < trajectory.joint_names.size(); ++j) {
        double low = trajectory.points.front().positions[j], high = low;
        for (const auto& point : trajectory.points) {
          low = std::min(low, point.positions[j]);
          high = std::max(high, point.positions[j]);
        }
        RCLCPP_INFO(node->get_logger(), "%s 范围: %.6f rad", trajectory.joint_names[j].c_str(), high - low);
      }
      moveit_lab::require(static_cast<bool>(moveit_lab::execute_plan(arm, plan)), std::string("Execution failed: ") + label);
      moveit_lab::require(rclcpp::sleep_for(std::chrono::milliseconds(500)), "Interrupted");
    };
    moveit_lab::require(arm.setNamedTarget("Home"), "Home target is missing");
    execute("Home");
    moveit_lab::require(arm.setJointValueTarget(std::vector<double>{0.5, -0.5, 0.3, 0.0, 0.0, 0.0}),
                        "Joint target is outside limits");
    execute("关节运动1");
    moveit_lab::require(arm.setNamedTarget("Home"), "Home target is missing");
    execute("Home");
    geometry_msgs::msg::Pose pose;
    pose.position.x = 0.4;
    pose.position.z = 0.3;
    pose.orientation.w = 1.0;
    moveit_lab::require(arm.setPoseTarget(pose, "gripper_centor_link"), "Invalid pose target");
    execute("笛卡尔运动1");
    RCLCPP_INFO(node->get_logger(), "演示完成");
  });
}
```

运行程序：

```bash
# COM260 终端
source ~/.config/ros2-course-com260-ch26-ch27/env.bash
ros2 launch xarm_moveit_config client.launch.py \
  package:=moveit_planning_cpp executable:=multi_target_planner use_sim_time:=false
```

在终端检查每次规划的轨迹点数、耗时及关节运动范围，同时在 RViz 观察对应运动。程序结束时停在最后一个末端目标。

![多目标规划结束后的 RViz 反馈模型](../lab_manuals_k3_com260_kit/images/ch27/multi-target-planner.png)

[观看多目标规划连续视频](../lab_manuals_k3_com260_kit/images/ch27/multi-target-planner.mp4)。程序依次执行 `Home`、关节目标、`Home` 和末端位置 `(0.4, 0.0, 0.3)`，并在终端输出各段轨迹的分析结果。

### 27.5.2 规划结果分析

轨迹分析使用规划结果中的关节轨迹。总时长必须同时计入秒和纳秒，单个关节的运动范围为整条轨迹上的最大值减最小值：

```cpp
const auto& trajectory = plan.trajectory_.joint_trajectory;
moveit_lab::require(!trajectory.points.empty(), "Planned trajectory has no points");
const auto& end = trajectory.points.back().time_from_start;
const double duration = end.sec + end.nanosec * 1e-9;
RCLCPP_INFO(node->get_logger(), "轨迹点数: %zu, 总时长: %.6fs, 规划耗时: %.6fs",
            trajectory.points.size(), duration, plan.planning_time_);
for (std::size_t j = 0; j < trajectory.joint_names.size(); ++j) {
  double low = trajectory.points.front().positions[j], high = low;
  for (const auto& point : trajectory.points) {
    low = std::min(low, point.positions[j]);
    high = std::max(high, point.positions[j]);
  }
  RCLCPP_INFO(node->get_logger(), "%s 范围: %.6f rad",
              trajectory.joint_names[j].c_str(), high - low);
}
```

上节的 `multi_target_planner` 已包含这段分析，比较关节目标与末端目标产生的轨迹。

### 27.5.3 官方要点——规划失败排错的官方文档三步诊断

先查看规划与执行各自的错误码，再在 RViz 中检查起点、目标和碰撞场景，最后查看 `move_group` 日志中的具体原因。`moveit_msgs/MoveItErrorCodes` 中 `SUCCESS=1`；`PLANNING_FAILED=-1`、`TIMED_OUT=-6`、`START_STATE_IN_COLLISION=-10`、`GOAL_IN_COLLISION=-12`、`NO_IK_SOLUTION=-31` 表示不同失败。可以查询当前安装的接口定义：

```bash
# COM260 终端
source ~/.config/ros2-course-com260-ch26-ch27/env.bash
ros2 interface show moveit_msgs/msg/MoveItErrorCodes
```

规划失败时检查目标是否可达、起点是否越限或碰撞、目标姿态与规划组是否匹配；执行失败还应检查轨迹控制器及当前状态。正常运行的 `move_group` 日志可在 x86 查看：

```bash
podman logs ros2-com260-ch26-moveit
```

## 课后练习

1. 编写 C++ 程序，控制六自由度机械臂依次运动到5个不同的关节目标位置，每次到达后输出当前关节值。

2. 使用逆运动学规划，让末端执行器沿Z轴上升0.1米、沿X轴移动0.2米、再回到初始位置。

3. 编写程序，分别使用命名位姿和关节目标两种方式控制机械臂运动到同一位置，比较代码复杂度和执行效果。

4. 使用 MoveIt C++ 的逆运动学求解器，计算末端位姿(x=0.4, y=0.2, z=0.2, roll=pi, pitch=0, yaw=0)对应的关节角度。

5. 编写正运动学程序，读取当前各关节角度，计算并输出末端执行器当前位姿。

---

## 仿真结合实例：C++ 关节目标与 xArm RViz 规划

### 目标与知识点对应

把关节空间目标接入 xArm6 的 MoveIt2 配置，在 RViz 观察规划与执行，由 C++ 程序读取规划结果和关节状态。

### 运行步骤

保持本章开头启动的 x86 仿真运行。在 COM260 运行 FK 参考程序：

```bash
# COM260 终端
source ~/.config/ros2-course-com260-ch26-ch27/env.bash
ros2 launch xarm_moveit_config client.launch.py \
  package:=moveit_fk_ik_lab_cpp executable:=fk_demo use_sim_time:=false
```

另开 COM260 终端观察关节反馈：

```bash
source ~/.config/ros2-course-com260-ch26-ch27/env.bash
ros2 topic echo /joint_states sensor_msgs/msg/JointState --once
```

在 RViz 中观察 `xarm` 规划组、`gripper_centor_link` 末端和规划轨迹。FK 参考程序先执行两个关节目标，再开合手爪并返回 Home。

![FK 参考程序到达关节目标并张开手爪](../lab_manuals_k3_com260_kit/images/ch27/fk-demo.png)

[观看 FK 参考程序连续视频](../lab_manuals_k3_com260_kit/images/ch27/fk-demo.mp4)。

### 源码与边界

本章示例位于 [`moveit_planning_cpp`](../src_k3_com260_kit/moveit_planning_cpp/)，FK／IK 参考程序位于 [`moveit_fk_ik_lab_cpp`](../src_k3_com260_kit/moveit_fk_ik_lab_cpp/)，模型与双端启动配置位于 [`xarm_moveit_config`](../src_k3_com260_kit/xarm_moveit_config/)。

程序的规划结果、执行结果和当前反馈应分别检查。`plan()` 成功只表示得到了规划轨迹；`execute()` 还需要控制器完成运动。

同一参考包中的 `ik_demo` 使用 RPY=`(0, π/2, 0)`，依次到达位置目标 `(0.3, 0.1, 0.25)` 和 `(0.35, 0.1, 0.25)`。运行命令见[实验指导书的参考代码步骤](../lab_manuals_k3_com260_kit/ch17_lab.md#1721-运行参考代码-moveit_fk_ik_lab_cpp)。下图展示两个目标之间的运动。

![IK 参考程序的两目标间运动](../lab_manuals_k3_com260_kit/images/ch27/ik-demo.gif)

[观看 IK 参考程序连续视频](../lab_manuals_k3_com260_kit/images/ch27/ik-demo.mp4)；[查看四个参考程序的终端录制](../lab_manuals_k3_com260_kit/images/ch27/fk-ik-reference.cast)。

完成全部操作后，在 x86 宿主机终端停止仿真：

```bash
cd ~/ROS2_RISCV_COM260_CH26_CH27
bash course_support/k3_com260_kit/scripts/x86-ch26-ch27.bash stop ch26-moveit
```

学习材料：

- [MoveIt 2 官方文档](https://moveit.picknik.ai/)
- [MoveIt 官方示例仓库](https://github.com/moveit/moveit2)
- [PickNik Academy](https://academy.picknik.ai/)
- [The Construct](https://www.theconstructsim.com/)
- [Robotics Back-End](https://roboticsbackend.com/)
