# MoveIt 基础示例

C++17／ROS 2 Humble。加载课程环境后构建：

```bash
cd ~/ROS2_RISCV_COM260_CH26_CH27
bash setup_course_k3_com260_kit.sh --build-ch26
source ~/.config/ros2-course-com260-ch26-ch27/env.bash
```

| 入口 | 操作 |
|---|---|
| `move_group_demo` | 规划并执行关节目标 `[0, 0.5, -0.5, 0, 0, 0]` |
| `planner_compare` | 比较 RRTConnect、PRM、RRT* 并执行三个规划结果，前两次执行后返回共同起点 |
| `collision_check` | 获取服务端当前 PlanningScene 并执行碰撞检查；可用 `joint_positions` 参数指定六个关节位置 |
| `scene_objects` | 添加或删除盒体、圆柱体、球体，并查询服务端确认结果 |
| `ik_test` | 请求 `(0.35, 0, 0.4) m`、单位四元数目标的逆解 |
| `fk_test` | 请求 `[0.5, -0.3, 0.2, 0, 0, 0]` 的末端位置 |
| `moveit_console` | 交互查询关节、记录和修改目标，规划并执行关节运动 |

规划客户端需要与服务端一致的模型配置和 `use_sim_time`。
`planner_compare` 使用 10 秒规划上限、100 次尝试，输出实际规划返回码、规划耗时、
轨迹时长、关节路径长度和采样点数；未配置相应规划器时直接报错。

保持 MoveIt 运行，在已加载课程环境的终端添加实验中的盒体：

```bash
ros2 run moveit_basics_cpp scene_objects --ros-args \
  -p operation:=add -p object_id:=box -p shape:=box \
  -p 'position:=[0.3, 0.0, 0.2]' -p 'dimensions:=[0.1, 0.3, 0.4]'
ros2 run moveit_basics_cpp scene_objects --ros-args -p operation:=remove -p object_id:=box
ros2 run moveit_basics_cpp ik_test
ros2 run moveit_basics_cpp fk_test
```

圆柱体 `shape:=cylinder` 的 `dimensions` 顺序为 `[高度, 半径]`；
球体 `shape:=sphere` 的 `dimensions` 为 `[半径]`，位置均使用 `[x, y, z]`，单位为米。
碰撞检查返回 0 表示查询完成，是否碰撞以 `collision` 和碰撞对输出为准；
服务或规划失败时返回非零退出码。

保持 MoveIt 和控制器运行，启动交互终端：

```bash
ros2 run moveit_basics_cpp moveit_console
```

依次输入以下命令，记录当前关节位置，将第一个关节目标设为 0.5 rad 后执行：

```text
use xarm
current
rec c
goal = c
goal[0] = 0.5
go goal
quit
```

`go` 在规划和执行均成功后输出目标名称及当前关节值；失败返回非零退出码。
输入 `quit`、按 Ctrl+D 或 Ctrl+C 退出交互终端。

IK 位置与原版的差异见[实验指导书](../../lab_manuals_k3_com260_kit/ch17_lab.md#17111-逆运动学验证)。
