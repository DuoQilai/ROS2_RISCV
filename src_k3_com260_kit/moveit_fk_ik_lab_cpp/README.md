# MoveIt FK/IK 实验

C++17／ROS 2 Humble。COM260 运行规划客户端，x86 运行 xArm、MoveIt 与控制器。

| 入口 | 顺序 |
|---|---|
| `fk_demo` | 两组手臂关节目标、夹爪开合、`Home` |
| `ik_demo` | `Home`、两个位姿目标、`Home` |
| `fk_ik_exercise` | 位姿目标、关节目标、`Home` |
| `rectangle_exercise` | `Home`、矩形起点、矩形路径、`Home` |

加载课程环境后构建：

```bash
cd ~/ROS2_RISCV_COM260_CH26_CH27
bash setup_course_k3_com260_kit.sh --build-ch26
source ~/.config/ros2-course-com260-ch26-ch27/env.bash
```

启动 xArm 仿真后，通过 `client.launch.py` 加载机器人模型和规划组。
客户端使用 KDL，x86 规划服务使用 TRAC-IK；模型、规划组和 `use_sim_time` 与服务端一致。
启动方式和模型配置见本章教案与实验手册。

规划或执行失败时程序返回非零退出码；成功完成全部目标后返回 0。
矩形路径的插值步长为 0.01 m、跳变阈值为 0，启用碰撞检查，路径完成率至少
为 0.999 才执行。每个普通目标执行后等待 1 秒，再进入下一步。
