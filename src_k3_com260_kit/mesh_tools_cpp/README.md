# 碰撞网格简化

`make_base_mesh` 按底座的半径 0.08 m、高度 0.09 m 生成 STL；`simplify_mesh` 用二次误差法简化至 500 面。输入、取回与显示步骤见[第25章教案](../../teaching_docs_k3_com260_kit/ch25_ROS2机械臂建模.md#256-3d模型导入)。

在 COM260 仓库根目录构建：

```bash
bash setup_course_k3_com260_kit.sh --build-ch25
source ~/.config/ros2-course-com260-ch24-ch25/env.bash
```

双端准备见[公共环境](../../lab_manuals_k3_com260_kit/ch00_common_setup.md#ch24)。
