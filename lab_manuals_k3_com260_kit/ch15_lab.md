# 第15章 实验指导书：机械臂基础与关节空间控制

## 仿真验证：xArm 关节状态发布与 RViz 可视化

### 实验目标

用四个 C++ 发布器向 `/joint_states` 发布关节状态，配合 `robot_state_publisher` 在 RViz 中观察往复运动与夹爪开合。前三个 xArm 发布器使用 8 个关节，`hello_arm_node` 使用 `joint1`～`joint3`、`finger1_joint`、`finger2_joint`，需切换到匹配的三自由度模型。

### 运行步骤

先完成[第24章公共环境](ch00_common_setup.md#ch24)。

```bash
# x86 终端 1：显示 xArm；不启动另一个关节发布器
cd ~/ROS2_RISCV_COM260_CH24_CH25
bash course_support/k3_com260_kit/scripts/x86-ch24-ch25.bash start-joints ch15
```

```bash
# COM260 终端 2：每次只运行一个；按 Ctrl+C 后再运行下一项
source ~/.config/ros2-course-com260-ch24-ch25/env.bash
ros2 run arm_joint_pub_lab arm_joints_pub1
# ros2 run arm_joint_pub_lab arm_gripper
# ros2 run arm_joint_pub_lab gripper_open_close
```

运行 `hello_arm_node` 前，先在 x86 切换模型：

```bash
# x86 终端 1
bash course_support/k3_com260_kit/scripts/x86-ch24-ch25.bash stop ch15
bash course_support/k3_com260_kit/scripts/x86-ch24-ch25.bash start-model ch15 \
  arm_description display_three_dof.launch.py gui:=false
```

```bash
# COM260 终端 2
ros2 run arm_joint_pub_lab hello_arm_node
```

```bash
# COM260 另一个终端
source ~/.config/ros2-course-com260-ch24-ch25/env.bash
ros2 topic echo /joint_states --once
```

### 观察与验收

RViz 中 xArm 模型跟随关节角运动：`arm_joints_pub1` 令 `arm_2_joint` 在 ±1.5rad 内往复摆动；`gripper_open_close` 令夹爪两指同步开合（0~0.65rad）；`ros2 topic echo` 输出的 8 个关节名必须与 xArm URDF 一致，`position` 与 `name` 等长；未提供速度和力矩时，`velocity`、`effort` 为空。`hello_arm_node` 的 5 个名称应与三自由度模型对应。源码见 `src_k3_com260_kit/arm_joint_pub_lab/`。

## 实际运行证据

![xArm 关节往复](images/ch24/arm_joints_pub1.png)

![关节运动过程](images/ch24/arm_joints_pub1.gif)

[关节往复录像](images/ch24/arm_joints_pub1.mp4) · [臂手联动录像](images/ch24/arm_gripper.mp4) · [夹爪开合录像](images/ch24/gripper_open_close.mp4) · [三自由度模型录像](images/ch24/hello_arm_node.mp4)。数值与周期见[第24章运行证据](runtime_evidence.md#ch24)。

> **对应理论章节**：第24章《机械臂基础知识》
> **实验课时**：2课时  
> **实验代码**：`src_k3_com260_kit/arm_joint_pub_lab/`（`arm_joint_pub_lab/` 功能包：四个关节状态发布器）  

## 实验目标
- 掌握 `sensor_msgs/JointState` 消息结构与发布方法
- 理解机械臂关节命名与 `robot_state_publisher` 的配合机制
- 会用定时器周期发布实现关节往复运动
- 理解关节空间控制的基本形式：直接指定各关节目标角
- 了解夹爪（平动指）开合控制与机械臂联动

## 实验环境
- COM260：Bianbu / ROS 2 Humble / C++17
- x86：课程 Humble 容器
- xArm 一体化仿真（`src_k3_com260_kit/xarm_ros2_arm_only`）
- RViz2
- `sensor_msgs/msg/JointState`（机器人标准关节接口）

## 参考代码说明
`src_k3_com260_kit/arm_joint_pub_lab/` 为 ament_cmake 功能包，CMake 安装四个 C++ 可执行文件：

```text
src_k3_com260_kit/arm_joint_pub_lab/
├── src/
│   ├── hello_arm_node.cpp
│   ├── arm_joints_pub1.cpp
│   ├── arm_gripper.cpp
│   └── gripper_open_close.cpp
├── CMakeLists.txt
└── package.xml
```

四个发布器的行为对照：

| 发布器 | 周期 | 行为 |
|------|------|------|
| `hello_arm_node` | 0.1s | 教学命名（`joint1`~`joint3`、`finger1/2_joint`）：`joint2` ±1.5rad 往复、`joint3=0.5×joint2`、夹爪同步开合，并打印关节角日志 |
| `arm_joints_pub1` | 0.05s | xArm 8 关节；`arm_2_joint` 以 0.015 步长在 ±1.5rad 间往复 |
| `arm_gripper` | 0.05s | 以 `cycle`（0~100 / 100~200）控制 `arm_1_joint`、`arm_4_joint` 与两指关节正反交替 |
| `gripper_open_close` | 0.05s | `gripper_1_joint`/`gripper_2_joint` 同步在 0~0.65rad 间开合 |

- 所有发布器都只写 `JointState` 的 `name` 与 `position`，由 `robot_state_publisher` 将关节角映射为模型位姿与 TF——这是关节空间控制的最低层接口，完整系统由控制器执行轨迹，再通过 `/joint_states` 反馈实际关节状态。
- 三个 xArm 发布器对应 6 个臂关节和 2 个夹爪关节；`hello_arm_node` 使用另一套关节名，按上方步骤切换模型。关节边界按固定步长判断，可能越过标称边界一个步长。

## 实验步骤

1. 构建实验包：

```bash
# COM260 终端
cd ~/ROS2_RISCV_COM260_CH24_CH25
bash setup_course_k3_com260_kit.sh --build-ch24
source ~/.config/ros2-course-com260-ch24-ch25/env.bash
```

2. x86 终端 1 启动 xArm 显示（如已启动则继续使用）：

```bash
# x86 终端 1
cd ~/ROS2_RISCV_COM260_CH24_CH25
bash course_support/k3_com260_kit/scripts/x86-ch24-ch25.bash start-joints ch15
```

3. COM260 终端 2 依次运行四个发布器（每次只运行一个，对比行为差异）；运行 `hello_arm_node` 前按上方步骤切换模型。

4. 终端 3 验证关节数据：

```bash
# COM260 终端 3
source ~/.config/ros2-course-com260-ch24-ch25/env.bash
ros2 topic echo /joint_states --once
```

5. 在 RViz 中观察：`arm_joints_pub1` 的 2 号关节往复、`gripper_open_close` 的夹爪开合；再用「关节名 → 数值」对照 URDF 的关节定义。

6. （可选）修改 `arm_joints_pub1.cpp` 的步长（0.015）与幅值（±1.5），再次运行 `--build-ch24` 并重启节点，观察往复速度变化。

7. 实验结束按 Ctrl+C 停止 COM260 发布器；在 x86 运行 `bash course_support/k3_com260_kit/scripts/x86-ch24-ch25.bash stop ch15` 关闭显示。

## 实验结果与分析

- `ros2 topic echo` 显示 `arm_2_joint` 的 position 随时间呈三角波往复（步长 0.015、范围 ±1.5rad），说明定时器 + 状态翻转即可实现连续关节运动。
- 夹爪两指关节数值同步增/减（0~0.65rad），与 URDF 中对称的指连杆定义对应，体现第24章所述平行夹爪的自由度结构。
- `robot_state_publisher` 以 `/joint_states` 为输入发布关节间 TF 与模型显示，验证了「关节空间控制只需给定关节角、无需逆运动学」的基本结论。

## 思考题

1. `JointState` 的 `name`/`position`/`velocity`/`effort` 数组为什么要等长对齐？`name` 顺序变化会影响什么？
2. 为什么关节空间控制只需指定各关节角，而不需要求解逆运动学？
3. `arm_gripper` 的 `cycle` 计数实现的是什么行为？与 `gripper_open_close` 的边界翻转写法有何异同？
4. 若把 `hello_arm_node` 的 `joint2` 步长从 0.02 改为 0.2，其角度-时间曲线会有什么变化？
5. 本章的 `/joint_states` 发布与第16章 `robot_state_publisher` 的关系是什么？在完整机械臂系统中谁负责真实关节状态的读取与发布？