# 笛卡尔路径实验

先完成[公共环境](../../lab_manuals_k3_com260_kit/ch00_common_setup.md#ch28)。COM260 运行 C++17 程序，x86 提供 Gazebo、MoveIt 和 RViz。

| 程序 | 内容 |
|---|---|
| `beeline_demo` | 三角形路径；cartesian 参数切换笛卡尔或逐点模式 |
| `line_path` | 四段直线路径 |
| `square_path` | 边长 0.12 m 方形路径，COM260 起点 x=0.35 m |
| `comparison` | 依次比较逐点规划与笛卡尔规划，COM260 整体沿 x 平移 0.05 m |
| `obstacle_avoidance` | 实验避障程序，按 Enter 推进 |

COM260 构建与运行（以 `beeline_demo` 为例）：

```bash
cd ~/ROS2_RISCV_COM260_CH28_CH29
bash setup_course_k3_com260_kit.sh --build-ch28
source ~/.config/ros2-course-com260-ch28-ch29/env.bash
ros2 run moveit_cartesian_lab_cpp beeline_demo \
  --ros-args --params-file ~/.config/ros2-course-com260-ch28-ch29/moveit-client.yaml
```

每次只运行一个运动程序。正常完成退出码为 0，规划或执行失败为 1，Ctrl+C 取消为 130。交互程序直接用 `ros2 run`，不要通过 `ros2 launch` 转发 Enter。

建包、逐节源码与位置适配说明见[第18章实验指导书](../../lab_manuals_k3_com260_kit/ch18_lab.md)。
