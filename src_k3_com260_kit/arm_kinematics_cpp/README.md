# 机械臂运动学

旋转、DH 正运动学、数值 IK、5000 点采样和关节/TF 监听见[第24章教案](../../teaching_docs_k3_com260_kit/ch24_机械臂基础知识.md)。DH 表前两轴重合，数值 IK 按 5 个独立方向求解可达目标；不能用于任意六维位姿。

在 COM260 仓库根目录构建：

```bash
bash setup_course_k3_com260_kit.sh --build-ch24
source ~/.config/ros2-course-com260-ch24-ch25/env.bash
```

双端准备见[公共环境](../../lab_manuals_k3_com260_kit/ch00_common_setup.md#ch24)。
