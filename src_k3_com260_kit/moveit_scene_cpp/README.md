# 规划场景示例

先完成[公共环境](../../lab_manuals_k3_com260_kit/ch00_common_setup.md#ch28)。COM260 运行 C++17 程序，x86 提供 Gazebo、MoveIt 和 RViz。

| 程序 | 内容 |
|---|---|
| `constrained_planner` | 依次演示位置、姿态和关节约束 |
| `obstacle_demo` | 添加桌子、球和盒体，规划到目标 |
| `obstacle_avoidance` | 两侧盒体之间的避障运动 |
| `attach_demo` | 工具附着、运动、返回 Home 与分离 |
| `collision_margin` | 设置 0.02 m 本地碰撞余量并检查当前场景 |
| `obstacles_demo` | 实验参考避障程序，按 Enter 推进 |
| `attach_reference` | 实验参考附着程序，按 Enter 推进 |
| `target_publisher` | 持续发布目标位姿与标记，按 Ctrl+C 退出 |

COM260 构建与运行（以 `constrained_planner` 为例）：

```bash
cd ~/ROS2_RISCV_COM260_CH28_CH29
bash setup_course_k3_com260_kit.sh --build-ch28
source ~/.config/ros2-course-com260-ch28-ch29/env.bash
ros2 run moveit_scene_cpp constrained_planner \
  --ros-args --params-file ~/.config/ros2-course-com260-ch28-ch29/moveit-client.yaml
```

每次只运行一个运动程序。正常完成退出码为 0，规划或执行失败为 1，Ctrl+C 取消为 130。交互程序直接用 `ros2 run`，不要通过 `ros2 launch` 转发 Enter。

各示例的步骤、坐标与说明见[第28章教案](../../teaching_docs_k3_com260_kit/ch28_MoveIt2笛卡尔空间与避障.md)。

`scene.hpp` 封装同步添加、附着和分离；只清理当前程序创建的物体，并恢复其修改前的允许碰撞矩阵。`cartesian.rviz` 只显示反馈中的机器人，方便观察实际执行。

`target_publisher` 使用 ROS 2 默认的 Ctrl+C 退出方式，正常关闭时退出码为 0。
