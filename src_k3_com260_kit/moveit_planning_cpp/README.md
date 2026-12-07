# MoveIt C++ 规划示例

C++17 / ROS 2 Humble。规划组使用 `xarm` 和 `gripper`，参考系为 `base_link`，末端为 `gripper_centor_link`。

| 程序 | 示例 |
|---|---|
| `basic_planner` | 设置关节目标 `[0.5,-0.3,0,0,0,0]`，规划并执行 |
| `goal_targets` | 列表、关节名称字典、Home 和末端位姿四种目标；读取当前反馈 |
| `joint_sequence` | Home、开爪、两个关节目标、闭爪、Home；夹爪后等待 0.5 秒 |
| `pose_sequence` | 三个末端目标，每个目标前返回 Home；姿态为 RPY=(π,0,0) |
| `direct_ik` | RobotState 直接 IK：目标 `(0.4,0.2,0.2)`、RPY=(π,0,0)，求解超时 0.1 秒，并输出 FK 回代 |
| `direct_fk` | 默认状态、指定关节值和当前反馈的 FK |
| `multi_target_planner` | Home、关节目标、Home、末端目标；输出轨迹点数、总时长、规划时间和关节运动范围 |

运行前需要加载机器人描述、语义模型及运动学配置，启动 MoveIt、xArm 控制器和状态发布器，并使用相同 DDS 域与仿真时钟。共享 ROS 节点与执行器入口来自 `moveit_fk_ik_lab_cpp`。

`direct_ik` 只计算关节解，不执行轨迹；其位置按 COM260 模型调整，差异见[对应教案](../../teaching_docs_k3_com260_kit/ch27_MoveIt2_C++规划.md#2742-直接逆运动学求解)。`direct_fk` 将默认状态和实时反馈分别输出。命名目标必须已在 SRDF 中定义；`horizontal` 和 `retract` 未提供完整的六关节数值，不能直接作为已有目标运行。

程序只在规划与执行成功后输出完成信息；失败时返回非零退出码。
