# 第26章 MoveIt2基础

> **课程**：ROS 2 C++17 编程（COM260 Kit / Humble）  
> **章节**：第26章  
> **课时**：2 课时（90 分钟）  
> **教学方式**：讲授 + 演示  

先完成[MoveIt 双端环境](../lab_manuals_k3_com260_kit/ch00_common_setup.md#ch26)。COM260 运行 C++ 客户端，x86 运行 MoveIt、控制器和 RViz。本章默认使用 Mock 控制器，两端均设置 `use_sim_time=false`。

26.2 节先使用空工作容器生成配置包，再启动课程规划环境。配置助手使用运行编号 `ch26-config`；后续 Mock 或 Gazebo 仿真统一使用 `ch26-moveit`。同一时间只运行一个课程容器。

COM260 的每个新终端先加载课程环境：

```bash
source ~/.config/ros2-course-com260-ch26-ch27/env.bash
```

---

## 学习目标

本章学习目标包括：理解MoveIt2的架构设计，掌握Setup Assistant配置流程，学会使用MoveGroupInterface API，理解OMPL运动规划器的工作原理，掌握碰撞检测的配置和使用。

## 26.1 MoveIt2架构

### 26.1.1 MoveIt2概述

MoveIt2是ROS2环境下最主流的机械臂运动规划框架，是ROS1 MoveIt的升级版本。它综合了运动规划、控制、3D感知、运动学和控制的最新成果，提供了开发先进机器人应用的易用平台。

```
┌──────────────────────────────────────────────────────┐
│                    MoveIt2 架构                        │
│                                                        │
│  ┌──────────┐    ┌──────────────────────────────┐     │
│  │ 用户接口  │───>│      move_group 节点         │     │
│  │(C++/Python)│   │  (核心集成器)                │     │
│  └──────────┘    └──────────────┬───────────────┘     │
│                                  │                      │
│        ┌─────────────────────────┼──────────────┐     │
│        │                         │              │     │
│  ┌─────▼──────┐    ┌─────────────▼─────┐  ┌────▼───┐ │
│  │ 运动规划器   │    │  规划场景监听器    │  │控制器  │ │
│  │ OMPL/STOMP  │    │  PlanningScene    │  │Manager │ │
│  └─────┬──────┘    └─────────────┬─────┘  └────┬───┘ │
│        │                         │              │      │
│  ┌─────▼─────────────────────────▼──────────────▼──┐  │
│  │           ros2_control (硬件抽象层)              │  │
│  │   FollowJointTrajectory / JointState 接口       │  │
│  └──────────────────────────────────────────────────┘  │
└──────────────────────────────────────────────────────┘
```

### 26.1.2 核心模块

**move_group节点**：

move_group是MoveIt2的核心集成器，将所有系统组件组合在一起，提供一系列可供用户自由使用的ROS2操作与服务。

常用的使用方式有三种：C++ API由`moveit_ros_planning_interface`包提供C++接口，Python API由`moveit_py`包提供Python接口，GUI则基于RViz2中的MotionPlanning插件。

**配置参数**：

| 参数 | 说明 | 来源 |
|------|------|------|
| robot_description | URDF机器人模型 | 参数服务器 |
| robot_description_semantic | SRDF语义模型 | 参数服务器 |
| kinematics.yaml | 运动学求解器配置 | MoveIt配置包 |
| joint_limits.yaml | 关节限制配置 | MoveIt配置包 |
| ompl_planning.yaml | OMPL规划器配置 | MoveIt配置包 |

### 26.1.3 规划场景（PlanningScene）

PlanningScene是MoveIt2中环境模型的核心概念，包含：

其中**RobotState**表示当前机器人状态（各关节位置），**CollisionObjects**是环境中的碰撞物体，**AttachedCollisionObjects**是附着在机器人上的物体，**OccupancyMap**则是环境占用地图。

### 26.1.4 运动规划流程

MoveIt2的典型运动规划流程：

```
用户设定目标 → move_group接收请求
                  → 查询规划场景（当前状态+环境）
                  → 调用运动学求解器（IK/FK）
                  → 调用运动规划器（OMPL等）
                  → 碰撞检测验证
                  → 返回规划轨迹
                  → 通过控制器执行轨迹
```

### 26.1.5 官方要点——MoveIt 官方文档：move_group 中枢与规划流水线

> 本节内容综合翻译自 MoveIt 2 官方文档（moveit.picknik.ai 的 Concepcepts、MoveItPy 与 Collision Checking 页面）、OMPL 官方文档（ompl.kavrakilab.org）以及 PickNik Academy 官方培训课程，另参考 The Construct 的 MoveIt 课程与 Robotics Back-End 的规划器对比教程。原文均为英文，此处为中文编译，供课后巩固与进阶阅读。

MoveIt 官方 Concepts 文档将 move_group 描述为系统唯一"上帝节点"：它持有机器人模型（robot model）、规划场景（planning scene）、规划流水线（planning pipeline）与控制器管理器（controller manager），对外只暴露 ROS 2 接口（action、service、topic）——这正是本章图 26.1 的结构。官方文档强调流水线级联机制：`planning_adapters`（如 FixStartStateBounds、AddTimeParameterization）先修正请求再交给规划器（planner），规划结果再做时间参数化，因此 OMPL 输出的是"关节路径"，时间参数化才赋予速度/加速度——练习第 4 题的含时路径本质上来自这一层。

## 26.2 MoveIt2 Setup Assistant

### 26.2.1 安装MoveIt2

按[公共环境](../lab_manuals_k3_com260_kit/ch00_common_setup.md#ch26)准备 MoveIt、C++ 客户端依赖与 x86 课程镜像。若先前已运行课程示例，先在 COM260 结束客户端；其他章节的容器按对应步骤停止。在 x86 宿主机停止已有的 `ch26-moveit`，然后启动空工作容器：

```bash
cd ~/ROS2_RISCV_COM260_CH26_CH27
bash course_support/k3_com260_kit/scripts/x86-ch26-ch27.bash stop ch26-moveit
bash course_support/k3_com260_kit/scripts/x86-ch26-ch27.bash start-workspace ch26-config
bash course_support/k3_com260_kit/scripts/x86-ch26-ch27.bash exec ch26-config bash
```

若 `ch26-config` 已在运行，直接执行最后一条 `exec` 命令进入，不再重复启动。在该容器终端检查依赖：

```bash
ros2 pkg prefix moveit_ros_move_group
ros2 pkg prefix moveit_ros_planning_interface
ros2 pkg prefix moveit_setup_assistant
```

### 26.2.2 启动配置助手

`xarm_description` 中的 `arm.urdf.xacro` 只定义机械臂宏，不能直接作为完整模型加载。配置助手使用 `xarm_moveit_config` 包内的 `xarm_setup.urdf.xacro` 入口。在上述 `ch26-config` 容器终端展开模型并检查：

```bash
mkdir -p /workspace/student_moveit_ws/src
xacro "$(ros2 pkg prefix xarm_moveit_config)/share/xarm_moveit_config/urdf/xarm_setup.urdf.xacro" \
  > /tmp/xarm_setup.urdf
check_urdf /tmp/xarm_setup.urdf
```

确认 `check_urdf` 成功解析模型后，在同一终端启动配置助手，按下一节生成配置包：

```bash
ros2 launch moveit_setup_assistant setup_assistant.launch.py
```

### 26.2.3 配置步骤详解

课程 xArm 的手臂规划组为 `xarm`，夹爪组为 `gripper`，规划末端为 `gripper_centor_link`。为其他机械臂生成配置时，组内关节和连杆必须来自所加载的 URDF。

**步骤1：加载机器人模型**

点击"Create New MoveIt Configuration Package"，点击"Browse"，选择 `/workspace/install/xarm_moveit_config/share/xarm_moveit_config/urdf/xarm_setup.urdf.xacro` 并加载。系统会自动解析机器人结构。

**步骤2：生成自碰撞免检矩阵**

点击"Generate Collision Matrix"，系统自动检测不可能发生碰撞的连杆对，将其加入免检列表，减少规划计算量。

```
自动碰撞矩阵示例：
base_link ↔ arm_2_link: 距离远，永不碰撞 → 免检
arm_1_link ↔ arm_2_link: 相邻连杆，碰撞检测 → 需检
arm_2_link ↔ arm_4_link: 距离远，永不碰撞 → 免检
```

**步骤3：添加虚拟关节（可选）**

本节展开的模型不包含世界坐标系连接，在配置助手中添加固定虚拟关节，将 `base_link` 连接到 `world`：

```xml
<virtual_joint name="base_footprint"
               type="fixed"
               parent_frame="world"
               child_link="base_link"/>
```

**步骤4：添加规划组**

规划组在语义上描述机器人的不同部分：

```yaml
# kinematics.yaml
xarm:
  kinematics_solver: kdl_kinematics_plugin/KDLKinematicsPlugin
  kinematics_solver_search_resolution: 0.005
  kinematics_solver_timeout: 0.005
  kinematics_solver_attempts: 3
```

规划组的配置方式有两种：基于关节（显式列出组包含的关节），或基于连杆（按连杆链自动确定关节）。

在配置助手中创建 `xarm` 组，选择上述 KDL 求解器，规划器下拉框选择 `RRTConnect`。添加从 `base_link` 到 `gripper_centor_link` 的运动链，其中六个活动关节为 `arm_1_joint`～`arm_6_joint`。创建 `gripper` 组时直接添加 `gripper_1_joint` 和 `gripper_2_joint`，Kinematic Solver 选择 `None`。

**步骤5：添加末端执行器**

指定手爪规划组为特定的末端执行器：

```xml
<end_effector name="gripper_ee"
              parent_link="arm_6_link"
              parent_group="xarm"
              group="gripper"/>
```

**步骤6：添加预设位姿**

以下 XML 片段展示前三个关节的写法。实际保存 `Home` 时六轴均设为 0；其他命名姿态需要填写完整的六轴目标。

```xml
<group_state name="Home" group="xarm">
    <joint name="arm_1_joint" value="0"/>
    <joint name="arm_2_joint" value="0"/>
    <joint name="arm_3_joint" value="0"/>
</group_state>

<group_state name="retract" group="xarm">
    <joint name="arm_1_joint" value="0"/>
    <joint name="arm_2_joint" value="-1.57"/>
    <joint name="arm_3_joint" value="1.57"/>
</group_state>
```

**步骤7：ROS2 Control配置**

Humble 的配置助手分别配置控制接口、ROS 2 控制器和 MoveIt 控制器。在左侧依次完成：

1. **ros2_control URDF Modifications**：Command Interfaces 选择 `position`，State Interfaces 选择 `position` 和 `velocity`，点击 **Add interfaces**。确认生成的接口包含六个机械臂关节和两个手爪关节。该配置使用 `mock_components/GenericSystem` 模拟硬件。
2. **ROS 2 Controllers**：点击为每个规划组自动添加 `JointTrajectoryController` 的按钮。检查 `xarm_controller` 包含 `arm_1_joint`～`arm_6_joint`，`gripper_controller` 包含 `gripper_1_joint`、`gripper_2_joint`，两者类型均为 `joint_trajectory_controller/JointTrajectoryController`。
3. **MoveIt Controllers**：点击为每个规划组自动添加 `FollowJointTrajectory` 的按钮。分别编辑两个同名控制器，确认 Type 为 `FollowJointTrajectory`、Action Namespace 为 `follow_joint_trajectory`、Default 为 `true`，然后保存。控制器名称与关节列表须与上一页一致。

重新打开已有配置时，生成前再次进入 **ros2_control URDF Modifications** 并点击 **Add interfaces**；生成后确认 `ros2_controllers.yaml` 中两个控制器的 `command_interfaces` 均为 `[position]`、`state_interfaces` 均为 `[position, velocity]`。

生成的 `config/ros2_controllers.yaml` 由 ros2_control 加载，结构如下：

```yaml
controller_manager:
  ros__parameters:
    update_rate: 100
    xarm_controller:
      type: joint_trajectory_controller/JointTrajectoryController
    gripper_controller:
      type: joint_trajectory_controller/JointTrajectoryController
    joint_state_broadcaster:
      type: joint_state_broadcaster/JointStateBroadcaster
xarm_controller:
  ros__parameters:
    joints: [arm_1_joint, arm_2_joint, arm_3_joint, arm_4_joint, arm_5_joint, arm_6_joint]
    command_interfaces: [position]
    state_interfaces: [position, velocity]
gripper_controller:
  ros__parameters:
    joints: [gripper_1_joint, gripper_2_joint]
    command_interfaces: [position]
    state_interfaces: [position, velocity]
```

**步骤8：生成配置包**

在 **Launch Files** 页保留默认勾选项，包括 Robot State Publisher、RViz、MoveGroup、Static TF、Spawn Controllers 和 Demo。`demo.launch.py` 会引用这些启动文件。在 **Author Information** 页填写自己的姓名和邮箱。

选择输出目录 `/workspace/student_moveit_ws/src/my_xarm_moveit_config`，点击"Generate Package"生成配置包。关闭配置助手窗口，回到 `ch26-config` 容器终端。

### 26.2.4 配置文件解析

生成包的主要文件如下。`xarm.urdf.xacro` 引入已加载的模型和控制接口，`initial_positions.yaml` 保存模拟硬件的初始关节位置。

```
my_xarm_moveit_config/
├── config/
│   ├── xarm.srdf                 # 语义描述
│   ├── xarm.urdf.xacro           # 模型与控制接口入口
│   ├── xarm.ros2_control.xacro   # Mock 硬件与关节接口
│   ├── initial_positions.yaml   # 初始关节位置
│   ├── kinematics.yaml          # 运动学配置
│   ├── joint_limits.yaml        # 关节极限
│   ├── moveit_controllers.yaml  # MoveIt 轨迹执行接口
│   ├── ros2_controllers.yaml    # ros2_control 控制器
│   └── moveit.rviz              # RViz 配置
└── launch/
    ├── rsp.launch.py
    ├── move_group.launch.py
    ├── moveit_rviz.launch.py
    ├── static_virtual_joint_tfs.launch.py
    ├── spawn_controllers.launch.py
    ├── demo.launch.py
    ├── setup_assistant.launch.py
    └── warehouse_db.launch.py
```

**joint_limits.yaml**：

```yaml
joint_limits:
  arm_1_joint:
    has_velocity_limits: true
    max_velocity: 0.5
    has_acceleration_limits: true
    max_acceleration: 0.5
  arm_2_joint:
    has_velocity_limits: true
    max_velocity: 0.5
    has_acceleration_limits: true
    max_acceleration: 0.5
```

**moveit_controllers.yaml**：

MoveIt 使用该文件把规划组的轨迹发送给两个 `FollowJointTrajectory` Action。Mock 模式也通过这两个控制器执行轨迹。

```yaml
moveit_controller_manager: moveit_simple_controller_manager/MoveItSimpleControllerManager
moveit_simple_controller_manager:
  controller_names: [xarm_controller, gripper_controller]
  xarm_controller:
    type: FollowJointTrajectory
    action_ns: follow_joint_trajectory
    default: true
    joints: [arm_1_joint, arm_2_joint, arm_3_joint, arm_4_joint, arm_5_joint, arm_6_joint]
  gripper_controller:
    type: FollowJointTrajectory
    action_ns: follow_joint_trajectory
    default: true
    joints: [gripper_1_joint, gripper_2_joint]
```

在 `ch26-config` 容器终端编译生成的配置包，并启动其演示：

```bash
cd /workspace/student_moveit_ws
colcon build --packages-select my_xarm_moveit_config
source install/setup.bash
ros2 launch my_xarm_moveit_config demo.launch.py
```

RViz 加载生成配置包中的机器人模型和规划组。在 MotionPlanning 面板选择 `xarm`，将目标设为 `Home`，点击 Plan 后再点击 Execute，观察执行状态。

![生成配置包的 Home 执行界面](../lab_manuals_k3_com260_kit/images/ch26/student-config-demo.png)

[生成配置包的演示录像](../lab_manuals_k3_com260_kit/images/ch26/student-config-demo.mp4)。

演示结束后按 Ctrl+C 关闭启动程序，再输入 `exit` 返回 x86 宿主机。停止空工作容器，启动后续示例使用的课程 Mock 环境：

```bash
cd ~/ROS2_RISCV_COM260_CH26_CH27
bash course_support/k3_com260_kit/scripts/x86-ch26-ch27.bash stop ch26-config
bash course_support/k3_com260_kit/scripts/x86-ch26-ch27.bash start ch26-moveit
bash course_support/k3_com260_kit/scripts/x86-ch26-ch27.bash exec ch26-moveit ros2 control list_controllers
```

等待 RViz 显示机械臂，并确认 `joint_state_broadcaster`、`xarm_controller` 和 `gripper_controller` 均为 `active`。后续示例共用这一容器，不重复启动。

## 26.3 MoveGroupInterface

### 26.3.1 基本概念

MoveGroupInterface是MoveIt2提供给用户的主要编程接口，支持C++和Python两种语言。它封装了运动规划、执行、运动学求解、碰撞检测等功能。

### 26.3.2 C++中的MoveGroupInterface初始化

将节点传入 `MoveGroupInterface`，设置目标容差、速度与加速度缩放。节点的 Executor 需要持续处理关节状态和规划结果；课程的 `runner.hpp` 管理其线程与退出。

```cpp
#include <vector>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include "moveit_fk_ik_lab_cpp/runner.hpp"

class MoveGroupDemo {
 public:
  explicit MoveGroupDemo(const rclcpp::Node::SharedPtr& node)
      : arm_(moveit_lab::make_group(node, "xarm")) {
    arm_.setGoalPositionTolerance(0.01);
    arm_.setGoalOrientationTolerance(0.01);
    arm_.setMaxVelocityScalingFactor(0.5);
    arm_.setMaxAccelerationScalingFactor(0.5);
  }

  void plan_to_joint_target(const std::vector<double>& joints) {
    moveit_lab::require(arm_.setJointValueTarget(joints), "Invalid joint goal");
    moveit_lab::execute(arm_, "joint goal");
  }

  void plan_to_pose_target(const geometry_msgs::msg::PoseStamped& pose) {
    moveit_lab::require(arm_.setPoseTarget(pose, "gripper_centor_link"), "Invalid pose goal");
    moveit_lab::execute(arm_, "pose goal");
  }

 private:
  moveit_lab::MoveGroup arm_;
};
```

`execute` 先取得当前状态，再规划并等待控制器执行完成；规划或执行失败时抛出异常，由程序入口返回非零退出码。

### 26.3.3 C++中的MoveGroupInterface

以下程序设置六关节目标 `[0.0, 0.5, -0.5, 0.0, 0.0, 0.0]`：

```cpp
#include <vector>
#include "moveit_fk_ik_lab_cpp/runner.hpp"

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "move_group_demo", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    moveit_lab::require(arm.setJointValueTarget(std::vector<double>{0.0, 0.5, -0.5, 0.0, 0.0, 0.0}),
                        "Joint goal is outside limits");
    moveit_lab::execute(arm, "joint target [0, 0.5, -0.5, 0, 0, 0]");
  });
}
```

在 COM260 执行，x86 的 RViz 中观察运动轨迹和关节位置：

```bash
# COM260 终端
source ~/.config/ros2-course-com260-ch26-ch27/env.bash
ros2 launch xarm_moveit_config client.launch.py \
  package:=moveit_basics_cpp executable:=move_group_demo use_sim_time:=false
```

程序完成目标后自动退出。需要中止时，在 COM260 运行终端按 Ctrl+C。

### 26.3.4 常用API方法

| 方法 | 功能 | 参数 |
|------|------|------|
| `setJointValueTarget()` | 设置关节目标 | 关节角度向量 |
| `setPoseTarget()` | 设置末端位姿目标 | Pose／PoseStamped 与末端连杆 |
| `setNamedTarget()` | 设置命名位姿 | 位姿名称字符串 |
| `setStartStateToCurrentState()` | 设置起始状态为当前 | 无 |
| `plan()` | 规划轨迹 | Plan 对象 |
| `execute()` | 执行轨迹 | Plan 或 RobotTrajectory |
| `getCurrentPose()` | 获取当前位姿 | 末端连杆名称 |
| `getCurrentJointValues()` | 获取当前关节值 | 无 |
| `setGoalTolerance()` | 设置目标容差 | 距离／角度容差 |
| `setMaxVelocityScalingFactor()` | 速度缩放 | 0.0～1.0 |
| `setMaxAccelerationScalingFactor()` | 加速度缩放 | 0.0～1.0 |

### 26.3.5 官方要点——MoveIt 编程接口与规划组件

MoveIt 提供 C++ `MoveGroupInterface` 和 Python `MoveItPy` 等接口。`MoveGroupInterface` 通过服务和 Action 与 `move_group` 通信；`MoveItPy` 可以在应用进程内持有规划场景和规划组件。两者都围绕机器人模型、起始状态、目标约束和规划结果组织程序。使用客户端时，需要持续接收当前关节状态，并分别检查规划和轨迹执行的返回值；规划成功并不表示控制器已经完成运动。

## 26.4 OMPL运动规划器

### 26.4.1 OMPL概述

OMPL（Open Motion Planning Library）是MoveIt2默认的运动规划算法库，包含多种基于采样的规划算法。这些算法在高维配置空间中搜索可行路径。

### 26.4.2 主要规划算法

**RRT（Rapidly-exploring Random Tree）**：

从起点开始，随机采样并扩展树状结构，直到到达目标区域。RRTConnect在起点和终点同时构建两棵树，加速收敛。

```
RRT算法流程：
1. 初始化树T，包含起始节点q_start
2. 循环直到到达目标或超时：
   a. 随机采样q_rand
   b. 找到T中最近的节点q_near
   c. 沿q_near→q_rand方向扩展一步得到q_new
   d. 检查q_near→q_new路径是否无碰撞
   e. 若无碰撞，将q_new加入T
   f. 若q_new接近目标，返回路径
```

**其他规划算法**：

| 算法 | 特点 | 适用场景 |
|------|------|---------|
| RRTConnect | 双向RRT，收敛快 | 通用场景 |
| PRM* | 渐进最优 | 多查询场景 |
| RRT* | 渐进最优RRT | 需要最优路径 |
| EST | 基于扩展空间树 | 狭窄通道 |
| KPIECE | 基于单元分割 | 高维空间 |

### 26.4.3 规划器配置

课程配置在 `xarm_moveit_config/config/ompl_planning.yaml` 中注册三个规划器：

```yaml
planning_plugin: ompl_interface/OMPLPlanner
request_adapters: default_planner_request_adapters/AddTimeOptimalParameterization
  default_planner_request_adapters/ResolveConstraintFrames default_planner_request_adapters/FixWorkspaceBounds
  default_planner_request_adapters/FixStartStateBounds default_planner_request_adapters/FixStartStateCollision
  default_planner_request_adapters/FixStartStatePathConstraints
planner_configs:
  RRTConnectkConfigDefault:
    type: geometric::RRTConnect
    range: 0.0
  PRMkConfigDefault:
    type: geometric::PRM
  RRTstarkConfigDefault:
    type: geometric::RRTstar
    range: 0.0
    goal_bias: 0.05
xarm:
  default_planner_config: RRTConnectkConfigDefault
  planner_configs:
  - RRTConnectkConfigDefault
  - PRMkConfigDefault
  - RRTstarkConfigDefault
  projection_evaluator: joints(arm_1_joint,arm_2_joint)
  longest_valid_segment_fraction: 0.005
gripper:
  default_planner_config: RRTConnectkConfigDefault
  planner_configs:
  - RRTConnectkConfigDefault
```

`planner_configs` 定义各算法的配置，规划组中的列表指定可用项。`range=0.0` 让 OMPL 选择扩展距离；`goal_bias` 是 RRT* 的目标采样概率。最大规划时间和尝试次数在客户端设置。

### 26.4.4 自定义规划参数

使用 `setPlannerId`、`setPlanningTime` 和 `setNumPlanningAttempts` 设置规划器、10 秒规划时间上限和 100 次尝试。比较时固定同一起点和目标 `[0, 0.5, -0.5, 0, 0, 0]`：

```cpp
#include <cmath>
#include <iomanip>
#include <utility>
#include <vector>
#include "moveit_fk_ik_lab_cpp/runner.hpp"

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "custom_planner_demo", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    auto start = arm.getCurrentState(10);
    moveit_lab::require(start != nullptr, "No current robot state");
    arm.setPlanningTime(10.0);
    arm.setNumPlanningAttempts(100);
    bool all_succeeded = true;
    for (const auto& [id, type] : std::vector<std::pair<std::string, std::string>>{
             {"RRTConnectkConfigDefault", "geometric::RRTConnect"},
             {"PRMkConfigDefault", "geometric::PRM"},
             {"RRTstarkConfigDefault", "geometric::RRTstar"}}) {
      const auto params = arm.getPlannerParams(id, "xarm");
      moveit_lab::require(params.count("type") && params.at("type") == type,
                          "Planner is not configured: " + id);
      arm.setPlannerId(id);
      arm.setStartState(*start);
      moveit_lab::require(arm.setJointValueTarget(std::vector<double>{0, 0.5, -0.5, 0, 0, 0}),
                          "Joint goal is outside limits");
      moveit_lab::MoveGroup::Plan plan;
      const auto result = arm.plan(plan);
      moveit_lab::require(moveit_lab::running(), "Planning interrupted");
      const auto& points = plan.trajectory_.joint_trajectory.points;
      const bool success = static_cast<bool>(result) && !points.empty();
      double length = 0;
      for (std::size_t i = 1; i < points.size(); ++i) {
        double squared = 0;
        for (std::size_t j = 0; j < points[i].positions.size(); ++j)
          squared += std::pow(points[i].positions[j] - points[i - 1].positions[j], 2);
        length += std::sqrt(squared);
      }
      std::cout << std::fixed << std::setprecision(6) << "planner=" << id
                << " code=" << result.val << " success=" << success
                << " planning_seconds=" << (success ? plan.planning_time_ : 0.0)
                << " trajectory_seconds=" << (success ? rclcpp::Duration(points.back().time_from_start).seconds() : 0.0)
                << " joint_path_length=" << length << " points=" << points.size() << '\n';
      all_succeeded &= success;
      if (success) {
        const auto executed = moveit_lab::execute_plan(arm, plan);
        moveit_lab::require(static_cast<bool>(executed), "Execution failed for " + id);
        std::cout << "planner=" << id << " execute_code=" << executed.val << '\n';
        if (id != "RRTstarkConfigDefault") {
          arm.setPlannerId("RRTConnectkConfigDefault");
          moveit_lab::require(arm.setJointValueTarget(*start), "Comparison start is outside limits");
          moveit_lab::execute(arm, "return to comparison start");
        }
      }
    }
    moveit_lab::require(all_succeeded, "At least one planner failed");
  });
}
```

先在 x86 的 MotionPlanning 面板选择 `xarm` 组，将目标设为 `Home` 并执行。保持机械臂不动，再在 COM260 运行：

```bash
# COM260 终端
source ~/.config/ros2-course-com260-ch26-ch27/env.bash
ros2 launch xarm_moveit_config client.launch.py \
  package:=moveit_basics_cpp executable:=planner_compare use_sim_time:=false
```

程序依次使用 RRTConnect、PRM 和 RRT* 规划，并执行每条成功规划的轨迹。前两次执行后，用 RRTConnect 返回启动时保存的关节状态，使三个规划器使用相同的起点和目标。三次均成功时共执行五条轨迹，最后停在目标位置；返回起点的两条轨迹不计入规划器比较数据。记录每个规划器的规划与执行返回码、规划耗时、轨迹时长、关节路径长度和采样点数。规划器带有随机采样，同一输入多次运行的结果可能不同；比较成功率时应重复同样的起点和目标。

本例使用 C++ 代码中设置的 10 秒规划时间上限和 100 次尝试，RViz 显示机械臂的当前状态与运动过程。

![三种规划器完成目标运动后的机械臂](../lab_manuals_k3_com260_kit/images/ch26/planner-comparison.png)

![RRT* 目标运动的原速节选](../lab_manuals_k3_com260_kit/images/ch26/planner-comparison.gif)

[三种规划器的连续运动录像](../lab_manuals_k3_com260_kit/images/ch26/planner-comparison.mp4) · [规划与执行终端输出](../lab_manuals_k3_com260_kit/images/ch26/planner-comparison.cast)。

### 26.4.5 规划时间与质量权衡

| planning_time | 成功率 | 路径质量 | 适用场景 |
|:---:|:---:|:---:|:---:|
| 0.5s | 低 | 一般 | 快速运动 |
| 2.0s | 中 | 较好 | 常规任务 |
| 10.0s | 高 | 最优 | 精密操作 |

### 26.4.6 官方要点——OMPL 官方文档：三大规划器定位

OMPL 官方手册（Kavraki 实验室）对练习第 3 题给出的选择依据是：RRTConnect 是"双树连接"式单查询规划器，在工业 6 轴场景中成功率与速度的平衡最好、使用最广；RRT* 是渐进最优算法（Asymptotically Optimal），路径更短但收敛需要大量采样，实践中常配合限时截断使用；PRM 是多查询规划器，一次建图多次查询，适合固定环境的重复抓取任务。Nav2/MoveIt 侧的 ompl_planning.yaml 中，`planner_id` 决定具体算法，`max_planning_time` 与 `max_iterations` 是两个最影响成功率的超参，官方 benchmark 工具（ompl::benchmark）可量化对比三种算法的成功率-时间曲线。

## 26.5 碰撞检测

### 26.5.1 碰撞检测机制

MoveIt2使用FCL（Flexible Collision Library）和Bullet进行碰撞检测，支持三种碰撞检测模式：自碰撞检测（检查机器人连杆之间的碰撞）、环境碰撞检测（检查机器人与环境物体的碰撞）和附着物体碰撞检测（检查附着在机器人上的物体与环境碰撞）。

### 26.5.2 碰撞检测配置

**自碰撞免检矩阵**：

通过在SRDF中定义免检对减少计算量：

```xml
<disable_collisions link1="base_link" link2="arm_2_link" reason="Never"/>
<disable_collisions link1="base_link" link2="arm_3_link" reason="Never"/>
<disable_collisions link1="base_link" link2="arm_4_link" reason="Adjacent"/>
```

**碰撞检测设置**：

```yaml
# 在MoveIt配置中
collision_detection:
  type: "FCL"          # 碰撞引擎
  padding: 0.01        # 碰撞安全余量（米）
  scale: 1.0           # 碰撞缩放比例
```

### 26.5.3 编程中的碰撞检测

从服务端读取当前规划场景，包含机器人状态、环境物体、附着物体及碰撞免检矩阵。随后在该场景中检查碰撞，并最多收集 10 个接触点：

```cpp
#include <moveit/planning_scene/planning_scene.h>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include "moveit_basics_cpp/service_call.hpp"

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "collision_check_demo", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    using Components = moveit_msgs::msg::PlanningSceneComponents;
    auto query = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
    query->components.components = Components::ROBOT_STATE | Components::ROBOT_STATE_ATTACHED_OBJECTS |
        Components::WORLD_OBJECT_GEOMETRY | Components::OCTOMAP | Components::TRANSFORMS |
        Components::ALLOWED_COLLISION_MATRIX | Components::LINK_PADDING_AND_SCALING;
    auto response = call_service<moveit_msgs::srv::GetPlanningScene>(node, "/get_planning_scene", query);
    planning_scene::PlanningScene scene(arm.getRobotModel());
    moveit_lab::require(scene.setPlanningSceneMsg(response->scene), "Failed to load the planning scene");
    auto state = scene.getCurrentState();
    if (node->has_parameter("joint_positions")) {
      const auto positions = node->get_parameter("joint_positions").as_double_array();
      moveit_lab::require(positions.size() == arm.getVariableCount(), "Expected six joint_positions");
      state.setJointGroupPositions("xarm", positions);
      state.update();
    }
    collision_detection::CollisionRequest request;
    request.contacts = true;
    request.max_contacts = 10;
    collision_detection::CollisionResult result;
    scene.checkCollision(request, result, state);
    std::cout << "collision=" << std::boolalpha << result.collision
              << " contacts=" << result.contact_count << '\n';
    for (const auto& [pair, contacts] : result.contacts)
      std::cout << pair.first << " <-> " << pair.second << " contacts=" << contacts.size() << '\n';
  });
}
```

保持 x86 的 MoveIt 运行，在 COM260 查询：

```bash
# COM260 终端
source ~/.config/ros2-course-com260-ch26-ch27/env.bash
ros2 launch xarm_moveit_config client.launch.py \
  package:=moveit_basics_cpp executable:=collision_check use_sim_time:=false
```

`collision=true` 表示检测到碰撞，后续行给出碰撞对；`collision=false` 表示该状态没有检测到碰撞。程序退出码 0 表示查询完成，不能将它解释为“没有碰撞”。

### 26.5.4 添加碰撞物体

盒体使用三个边长，圆柱体使用高度和半径，球体使用半径。位置均以 `base_link` 为参考，单位为米；通过 `ADD` 和 `REMOVE` 更新服务端场景：

```cpp
#include <algorithm>
#include <moveit_msgs/srv/apply_planning_scene.hpp>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include "moveit_basics_cpp/service_call.hpp"

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "obstacle_manager", [](const auto& node) {
    const auto operation = node->get_parameter("operation").as_string();
    moveit_lab::require(operation == "add" || operation == "remove", "operation must be add or remove");
    moveit_msgs::msg::CollisionObject object;
    object.id = node->get_parameter("object_id").as_string();
    object.header.frame_id = "base_link";
    object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
    if (operation == "add") {
      const auto shape = node->get_parameter("shape").as_string();
      const auto position = node->get_parameter("position").as_double_array();
      moveit_lab::require(position.size() == 3, "position requires x, y, z");
      shape_msgs::msg::SolidPrimitive primitive;
      if (shape == "box") primitive.type = primitive.BOX;
      else if (shape == "cylinder") primitive.type = primitive.CYLINDER;
      else if (shape == "sphere") primitive.type = primitive.SPHERE;
      else throw std::runtime_error("shape must be box, cylinder or sphere");
      const auto values = node->get_parameter("dimensions").as_double_array();
      primitive.dimensions.assign(values.begin(), values.end());
      const std::size_t dimensions = shape == "box" ? 3 : (shape == "cylinder" ? 2 : 1);
      moveit_lab::require(primitive.dimensions.size() == dimensions &&
                          std::all_of(primitive.dimensions.begin(), primitive.dimensions.end(), [](double x) { return x > 0; }),
                          "Invalid shape dimensions");
      geometry_msgs::msg::Pose pose;
      pose.position.x = position[0];
      pose.position.y = position[1];
      pose.position.z = position[2];
      pose.orientation.w = 1;
      object.operation = object.ADD;
      object.primitives.push_back(primitive);
      object.primitive_poses.push_back(pose);
    }
    auto update = std::make_shared<moveit_msgs::srv::ApplyPlanningScene::Request>();
    update->scene.is_diff = true;
    update->scene.robot_state.is_diff = true;
    update->scene.world.collision_objects = {object};
    moveit_lab::require(call_service<moveit_msgs::srv::ApplyPlanningScene>(
        node, "/apply_planning_scene", update)->success, "Scene update failed");
    auto query = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
    query->components.components = moveit_msgs::msg::PlanningSceneComponents::WORLD_OBJECT_NAMES;
    const auto result = call_service<moveit_msgs::srv::GetPlanningScene>(node, "/get_planning_scene", query);
    const auto& objects = result->scene.world.collision_objects;
    const bool present = std::any_of(objects.begin(), objects.end(),
                                    [&](const auto& item) { return item.id == object.id; });
    moveit_lab::require(present == (operation == "add"), "Scene update was not observed");
    std::cout << "object=" << object.id << " operation=" << operation << " present=" << present << '\n';
  });
}
```

在 COM260 终端添加盒体：

```bash
source ~/.config/ros2-course-com260-ch26-ch27/env.bash
ros2 run moveit_basics_cpp scene_objects --ros-args \
  -p operation:=add -p object_id:=box -p shape:=box \
  -p 'position:=[0.3, 0.0, 0.2]' -p 'dimensions:=[0.1, 0.3, 0.4]'
```

再使用以下演示输入添加圆柱体与球体：

```bash
# COM260 终端
ros2 run moveit_basics_cpp scene_objects --ros-args \
  -p operation:=add -p object_id:=cylinder -p shape:=cylinder \
  -p 'position:=[-0.3, 0.0, 0.2]' -p 'dimensions:=[0.4, 0.05]'
ros2 run moveit_basics_cpp scene_objects --ros-args \
  -p operation:=add -p object_id:=sphere -p shape:=sphere \
  -p 'position:=[0.0, 0.0, 0.2]' -p 'dimensions:=[0.1]'
```

在 RViz 的 PlanningScene 中观察三种形状，再运行上一节的 `collision_check`，记录当前机械臂与场景的实际碰撞对。完成观察后移除物体，再次查询碰撞情况：

```bash
# COM260 终端
for object in box cylinder sphere; do
  ros2 run moveit_basics_cpp scene_objects --ros-args \
    -p operation:=remove -p object_id:="$object"
done
ros2 launch xarm_moveit_config client.launch.py \
  package:=moveit_basics_cpp executable:=collision_check use_sim_time:=false
```

每次更新都查询服务端确认物体是否存在；删除后在 RViz 中确认场景恢复，再继续其他规划示例。

### 26.5.5 官方要点——碰撞检测官方模式与 PickNik Academy

MoveIt 官方 Collision Checking 页面说明默认后端是 FCL，并把碰撞对象分成三类：环境物体（collision object，unfixed）、附着物体（attached body，随末端执行器移动）与自碰撞（self-collision）——与本章 26.5 三类检测一一对应；合法的物体形状（box、sphere、cylinder、convex、mesh buffer）与"添加到 planning scene 后规划器自动避让"的行为也都是官方约定。PickNik Academy（MoveIt 官方培训机构，由 MoveIt 维护方 PickNik 运营）提供的 ROS 2 级别文档化培训直接对应本章四节内容，适合每一节结束后的官方同步练习，The Construct 与 Robotics Back-End 的课程则补充了从零构建配置包的完整视频演示。

## 26.6 启动MoveIt2

### 26.6.1 真实硬件启动

本仓库的 `xarm_ros2_arm_only` 仅配置仿真，不提供真实硬件驱动入口。真实硬件
需要使用设备厂商提供的 driver、控制器和 MoveIt 配置，并将规划组、关节名和
控制器映射迁移到对应工作区；不要直接使用下面的仿真命令控制实体机械臂。

### 26.6.2 仿真模式启动

默认的 Mock 模式使用系统时钟；Gazebo 模式使用 `/clock`。切换模式前，在 COM260 结束当前客户端，然后在 x86 宿主机停止原容器：

```bash
cd ~/ROS2_RISCV_COM260_CH26_CH27
bash course_support/k3_com260_kit/scripts/x86-ch26-ch27.bash stop ch26-moveit

# 方式一：Mock 控制器 + MoveIt + RViz
bash course_support/k3_com260_kit/scripts/x86-ch26-ch27.bash start ch26-moveit gazebo:=false
```

切换到 Gazebo 模式：

```bash
# x86 宿主机终端
bash course_support/k3_com260_kit/scripts/x86-ch26-ch27.bash stop ch26-moveit
bash course_support/k3_com260_kit/scripts/x86-ch26-ch27.bash start ch26-moveit gazebo:=true
```

一次只运行一种模式。使用 Gazebo 时，COM260 客户端命令中的 `use_sim_time:=false` 改为 `use_sim_time:=true`。

![Gazebo 中机械臂到达关节目标](../lab_manuals_k3_com260_kit/images/ch26/gazebo-joint-target.png)

![Gazebo 中的关节目标执行过程](../lab_manuals_k3_com260_kit/images/ch26/gazebo-joint-target.gif)

[观看 Gazebo 连续运行录像](../lab_manuals_k3_com260_kit/images/ch26/gazebo-joint-target.mp4)。`move_group_demo` 从 Home 执行关节目标 `[0,0.5,-0.5,0,0,0]`；对照 Gazebo 中的机械臂运动与客户端执行结果。

### 26.6.3 启动文件解析

`xarm_moveit_config/demo.launch.py` 加载配套的 URDF、SRDF、运动学、关节限位和 OMPL 配置，然后启动 `move_group` 与 RViz。Mock 模式启动 `mock_components` 和轨迹控制器；Gazebo 模式加载 `xarm_ros2_arm_only` 的仿真与控制器。

COM260 的 `client.launch.py` 为 C++ 节点传入相同的模型描述、规划组语义及关节限位，本地运动学求解使用 KDL；x86 的 `move_group` 和 RViz 使用 TRAC-IK。两端 `use_sim_time` 必须与所选模式一致，节点才能正确比较关节状态的时间戳。

## 课后练习

1. 使用MoveIt2 Setup Assistant为一个六自由度机械臂配置MoveIt2环境，生成完整的配置包。

2. 编写C++程序，使用MoveGroupInterface API控制机械臂运动到多个关节目标位置，并记录规划时间。

3. 修改ompl_planning.yaml配置文件，设置不同的规划器（RRTConnect、PRM、RRT*），比较各规划器的规划成功率和路径质量。

4. 编写程序在规划场景中添加障碍物（盒体、球体、圆柱体），测试碰撞检测功能。

5. 解释MoveIt2的完整运动规划流程，从用户请求到轨迹执行的各个步骤。

---

## 仿真结合实例：xArm6 的 OMPL 规划与碰撞检查

### 目标与知识点对应

使用课程提供的 MoveIt2 配置加载 URDF、SRDF、运动学和 OMPL 参数，在 RViz 中完成一次 xArm 关节空间规划，并在 Gazebo 模式下检查控制器连接。

### 运行步骤

继续使用本章已启动的 `ch26-moveit`。下面的客户端命令使用 Mock 模式；若当前为 Gazebo 模式，按 26.6.2 先停止该容器并切回 Mock，或将客户端时钟改为 `use_sim_time:=true`。若此前已停止仿真，按 26.6.2 重新启动所需模式。

在 RViz 的 MotionPlanning 面板选择 `xarm` 规划组，改变目标关节状态后，目标模型立即更新；点击 Plan，观察轨迹后执行。COM260 的程序入口为：

```bash
# COM260 终端
source ~/.config/ros2-course-com260-ch26-ch27/env.bash
ros2 launch xarm_moveit_config client.launch.py \
  package:=moveit_basics_cpp executable:=move_group_demo use_sim_time:=false
```

需要观察 Gazebo 控制链时，按 26.6.2 切换到 Gazebo 模式，然后在 x86 宿主机查询控制器：

```bash
bash course_support/k3_com260_kit/scripts/x86-ch26-ch27.bash exec ch26-moveit ros2 control list_controllers
```

结束时，先在 COM260 按 Ctrl+C 停止仍在运行的客户端，再在 x86 宿主机停止容器：

```bash
bash course_support/k3_com260_kit/scripts/x86-ch26-ch27.bash stop ch26-moveit
```

### 观察结果与边界

RViz 显示规划轨迹和碰撞模型；规划器、关节限位和规划组可在配置文件中核对。执行目标后检查实际关节状态与控制器结果，停止后确认相关窗口和节点退出。

### 源码

- [MoveIt 基础示例](../src_k3_com260_kit/moveit_basics_cpp/)
- [xArm MoveIt 配置与双端启动](../src_k3_com260_kit/xarm_moveit_config/)
- [xArm 仿真与控制器](../src_k3_com260_kit/xarm_ros2_arm_only/)

学习材料：
- MoveIt 2 官方文档 —— Concepts、MoveItPy 与 Collision Checking：https://moveit.picknik.ai/
- OMPL 官方文档 —— 规划器与 benchmark：https://ompl.kavrakilab.org/
- PickNik Academy —— MoveIt 官方培训课程：https://academy.picknik.ai/
- The Construct —— MoveIt 2 课程：https://www.theconstructsim.com/
- Robotics Back-End —— MoveIt 规划器对比教程：https://roboticsbackend.com/
