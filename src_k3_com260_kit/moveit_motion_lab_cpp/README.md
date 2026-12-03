# MoveIt 运动规划实验

C++17 / ROS 2 Humble，使用 `MoveGroupInterface`。规划组为 `xarm` 和 `gripper`，末端为 `gripper_centor_link`，参考坐标系为 `base_link`。

| 程序 | 内容 |
|---|---|
| `joint_space_planner` | Home、三个关节目标、Home |
| `ik_planner` | Home、前方／右侧／左侧／上方四个位姿、Home |
| `velocity_controlled_planner` | 同一关节目标的 0.2、0.5、1.0 速度与加速度缩放比较 |
| `gripper_controller` | 张开、闭合、半开、张开 |
| `complete_sequence` | Home、准备、抓取、提起、放置、Home 的关节与手爪动作序列 |
| `state_monitor` | 每 2 秒打印六个机械臂关节的位置，按 Ctrl+C 退出 |

运行前启动 xArm 的 MoveIt、控制器和状态发布器，使用相同 DDS 域与仿真时钟。节点需要 `robot_description`、`robot_description_semantic` 及对应运动学参数。构建时同时提供 `moveit_fk_ik_lab_cpp`，其共享入口负责 ROS 节点、执行器和正常退出。

各运动程序检查规划和执行返回值，失败时返回非零退出码。`ik_planner` 逐一记录四个目标的规划和执行结果，失败后继续下一目标，最后返回 Home；只要有目标失败，退出码便为非零。`complete_sequence` 演示机械臂和手爪的动作顺序，不添加或附着仿真物体。速度对比结束于最后一个关节目标。
