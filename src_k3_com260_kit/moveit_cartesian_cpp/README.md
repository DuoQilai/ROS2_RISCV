# 笛卡尔路径示例

先完成[公共环境](../../lab_manuals_k3_com260_kit/ch00_common_setup.md#ch28)。COM260 运行 C++17 程序，x86 提供 Gazebo、MoveIt 和 RViz。

| 程序 | 内容 |
|---|---|
| `cartesian_line` | 矩形路径：下、右、上、返回，各边 0.1 m |
| `cartesian_arc` | Y-Z 平面半径 0.1 m 圆弧，角度步长 0.015 rad |
| `curve_paths` | S 形与锯齿路径，依次执行 |

COM260 构建与运行（以 `cartesian_line` 为例）：

```bash
cd ~/ROS2_RISCV_COM260_CH28_CH29
bash setup_course_k3_com260_kit.sh --build-ch28
source ~/.config/ros2-course-com260-ch28-ch29/env.bash
ros2 run moveit_cartesian_cpp cartesian_line \
  --ros-args --params-file ~/.config/ros2-course-com260-ch28-ch29/moveit-client.yaml
```

每次只运行一个运动程序。正常完成退出码为 0，规划或执行失败为 1，Ctrl+C 取消为 130。交互程序直接用 `ros2 run`，不要通过 `ros2 launch` 转发 Enter。

各示例的步骤、坐标与说明见[第28章教案](../../teaching_docs_k3_com260_kit/ch28_MoveIt2笛卡尔空间与避障.md)。

`paths.hpp` 只封装位姿构造、目标执行和笛卡尔覆盖率检查。完整路径覆盖率达到 1.0 才执行，碰撞检查保持开启。
