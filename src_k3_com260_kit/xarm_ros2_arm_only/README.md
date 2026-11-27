# xArm 仿真与关节显示

x86 运行 Humble / Gazebo Harmonic / MoveIt 2，模型资源由仓库中的 `src/xarm_description` 提供。构建和启动见[公共环境](../../lab_manuals_k3_com260_kit/ch00_common_setup.md#ch24)与[第24章教案](../../teaching_docs_k3_com260_kit/ch24_机械臂基础知识.md)。

`arm_only.launch.py` 启动 Gazebo 与三个控制器。纯关节显示使用 `arm_joint_display.launch.py` 加载 MoveIt/RViz 和状态发布器，由 COM260 提供关节消息。

Humble 使用字符串形式的 OMPL 适配器配置；Gazebo 控制插件通过 `robot_param_node` 查询 `arm_only_robot_state_publisher`。两者均配置在本包，原 x86 包保持独立。
