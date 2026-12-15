# 抓取与放置示例

先完成[公共环境](../../lab_manuals_k3_com260_kit/ch00_common_setup.md#ch29)。COM260 运行 C++17 程序，x86 提供 Gazebo、MoveIt 和 RViz。

| 程序 | 内容 |
|---|---|
| `grasp_poses` | 顶部、侧面抓取位姿及矩阵转换计算 |
| `gripper_control` | 夹爪角度控制与分段轨迹执行 |
| `attach_shapes` | 依次附着盒体和圆柱，移动后分离 |
| `pick_and_place` | 完整接近、夹取、附着、搬运、释放流程 |
| `multi_object_sorter` | 按红、蓝、默认三个类别依次搬运目标 |
| `conveyor_grasp` | 订阅检测位姿并执行运动序列，按 Ctrl+C 退出 |
| `palletizing` | 输出码垛位置与各层高度，不驱动机械臂 |

COM260 构建与运行（以 `grasp_poses` 为例）：

```bash
cd ~/ROS2_RISCV_COM260_CH28_CH29
bash setup_course_k3_com260_kit.sh --build-ch29
source ~/.config/ros2-course-com260-ch28-ch29/env.bash
ros2 run moveit_grasp_cpp grasp_poses \
  --ros-args --params-file ~/.config/ros2-course-com260-ch28-ch29/moveit-client.yaml
```

每次只运行一个运动程序。正常完成退出码为 0，规划或执行失败为 1，Ctrl+C 取消为 130。交互程序直接用 `ros2 run`，不要通过 `ros2 launch` 转发 Enter。

各示例的步骤、坐标与说明见[第29章教案](../../teaching_docs_k3_com260_kit/ch29_抓取与放置编程.md)。

`grasp.hpp` 封装抓取与放置动作顺序。物体搬运采用 MoveIt 规划场景附着，Gazebo 提供关节反馈；`conveyor_grasp` 接收目标位姿并执行运动序列，完整物体附着流程见 `pick_and_place`。
