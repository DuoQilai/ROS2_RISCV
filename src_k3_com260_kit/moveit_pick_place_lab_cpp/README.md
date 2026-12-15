# 抓取与放置实验

先完成[公共环境](../../lab_manuals_k3_com260_kit/ch00_common_setup.md#ch29)。COM260 运行 C++17 程序，x86 提供 Gazebo、MoveIt 和 RViz。

| 程序 | 内容 |
|---|---|
| `pick_place_reference` | 参考抓放：沿 X 接近、附着、提升、放置、撤离 |
| `pick_place_demo` | 按指定关节目标执行抓放 |
| `cartesian_pick_place` | 按指定步数垂直下降、提起的笛卡尔抓放 |
| `pick_place_server` | Trigger 服务运动序列，按 Ctrl+C 退出 |

COM260 构建与运行（以 `pick_place_reference` 为例）：

```bash
cd ~/ROS2_RISCV_COM260_CH28_CH29
bash setup_course_k3_com260_kit.sh --build-ch29
source ~/.config/ros2-course-com260-ch28-ch29/env.bash
ros2 run moveit_pick_place_lab_cpp pick_place_reference \
  --ros-args --params-file ~/.config/ros2-course-com260-ch28-ch29/moveit-client.yaml
```

每次只运行一个运动程序。正常完成退出码为 0，规划或执行失败为 1，Ctrl+C 取消为 130。交互程序直接用 `ros2 run`，不要通过 `ros2 launch` 转发 Enter。

建包、逐节源码与位置适配说明见[第18章实验指导书](../../lab_manuals_k3_com260_kit/ch18_lab.md)。
