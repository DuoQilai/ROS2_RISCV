# 第28章 MoveIt2笛卡尔空间与避障

> **课程**：ROS 2 C++17 编程（COM260 Kit / Humble）  
> **章节**：第28章  
> **课时**：2 课时（90 分钟）  
> **教学方式**：讲授 + 演示  

---

先完成[公共环境](../lab_manuals_k3_com260_kit/ch00_common_setup.md#ch28)的构建与双端配置。COM260 运行 C++ 程序，x86 运行 Gazebo、MoveIt 和 RViz。

在 x86 宿主机终端启动仿真；若 `ch28-moveit` 已运行，继续使用该容器：

```bash
cd ~/ROS2_RISCV_COM260_CH28_CH29
bash course_support/k3_com260_kit/scripts/x86-ch28-ch29.bash start ch28-moveit gazebo:=true
```

等待 RViz 显示机械臂及 `/joint_states` 更新，再运行下面的示例。每次只运行一个运动程序；交互式示例按 Enter 推进，按 Ctrl+C 停止。运动完成后检查程序的执行结果与实际反馈，再启动下一个程序。

## 学习目标

本章学习目标包括：掌握笛卡尔路径规划的方法；理解位姿约束和路径约束的概念；学会在规划场景中添加障碍物；掌握避障规划的配置和调试。

## 28.1 笛卡尔路径规划

### 28.1.1 直线轨迹规划

笛卡尔空间规划要求机械臂末端沿指定路径运动，MoveIt2使用`computeCartesianPath`函数计算笛卡尔路径。

MoveIt2 的 C++ 接口为 `computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory, avoid_collisions)`：`waypoints` 为路径点列表，`eef_step` 为末端插值步长（米），`jump_threshold` 为关节跳跃阈值（0 表示关闭该检查），`avoid_collisions` 控制碰撞检查。函数返回路径覆盖率 `fraction`，轨迹写入 `trajectory`。

```cpp
#include <vector>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <moveit_fk_ik_lab_cpp/runner.hpp>

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "cartesian_line_planner", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    moveit_lab::require(arm.setEndEffectorLink("gripper_centor_link"), "Missing end effector");
    arm.setGoalPositionTolerance(0.005);
    arm.setGoalOrientationTolerance(0.005);
    moveit_lab::require(arm.setNamedTarget("Home"), "Missing Home target");
    moveit_lab::execute(arm, "Home");

    geometry_msgs::msg::Pose target;
    target.position.x = 0.4;
    target.position.z = 0.35;
    target.orientation.w = 1.0;
    moveit_lab::require(arm.setPoseTarget(target), "Invalid start pose");
    moveit_lab::execute(arm, "矩形起点");

    const auto start = arm.getCurrentPose().pose;
    auto waypoint = start;
    std::vector<geometry_msgs::msg::Pose> waypoints{start};
    waypoint.position.z -= 0.1;
    waypoints.push_back(waypoint);
    waypoint.position.y += 0.1;
    waypoints.push_back(waypoint);
    waypoint.position.z += 0.1;
    waypoints.push_back(waypoint);
    waypoints.push_back(start);

    arm.setStartStateToCurrentState();
    moveit_msgs::msg::RobotTrajectory trajectory;
    double fraction = 0.0;
    for (int attempt = 1; fraction < 1.0 && attempt <= 100; ++attempt) {
      moveit_lab::require(moveit_lab::running(), "Planning interrupted");
      fraction = arm.computeCartesianPath(waypoints, 0.01, 0.0, trajectory, true);
      if (attempt % 10 == 0)
        RCLCPP_INFO(node->get_logger(), "尝试 %d/100, 覆盖率: %.1f%%", attempt, fraction * 100);
    }
    moveit_lab::require(fraction >= 1.0, "Cartesian planning incomplete: " + std::to_string(fraction));
    moveit_lab::require(static_cast<bool>(moveit_lab::execute_plan(arm, trajectory)), "Cartesian execution failed");
    RCLCPP_INFO(node->get_logger(), "笛卡尔路径规划成功，覆盖率: %.6f", fraction);
    moveit_lab::require(arm.setNamedTarget("Home"), "Missing Home target");
    moveit_lab::execute(arm, "Home");
  });
}
```

在 COM260 终端运行：

```bash
source ~/.config/ros2-course-com260-ch28-ch29/env.bash
ros2 run moveit_cartesian_cpp cartesian_line \
  --ros-args --params-file ~/.config/ros2-course-com260-ch28-ch29/moveit-client.yaml
```

![矩形路径的实际关节运动](../lab_manuals_k3_com260_kit/images/ch28/rectangle.png)

![矩形路径的实际关节运动片段](../lab_manuals_k3_com260_kit/images/ch28/rectangle.gif)

[完整录像](../lab_manuals_k3_com260_kit/images/ch28/rectangle.mp4) · [终端记录](../lab_manuals_k3_com260_kit/images/ch28/rectangle.cast)。GIF 为原速运动片段，完整过程见录像。

### 28.1.2 圆弧轨迹规划

`computeCartesianPath`支持直线路径，但可以通过微分思想实现圆弧轨迹：将圆弧切分为多个小线段，用线段近似圆弧。

```cpp
#include <cmath>
#include <vector>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <moveit_fk_ik_lab_cpp/runner.hpp>

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "cartesian_arc_planner", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    moveit_lab::require(arm.setEndEffectorLink("gripper_centor_link"), "Missing end effector");
    arm.setGoalPositionTolerance(0.001);
    arm.setGoalOrientationTolerance(0.001);
    arm.setMaxVelocityScalingFactor(0.5);
    arm.setMaxAccelerationScalingFactor(0.5);
    moveit_lab::require(arm.setNamedTarget("Home"), "Missing Home target");
    moveit_lab::execute(arm, "Home");

    geometry_msgs::msg::Pose target;
    target.position.x = 0.4;
    target.position.z = 0.35;
    target.orientation.w = 1.0;
    moveit_lab::require(arm.setPoseTarget(target), "Invalid arc center");
    moveit_lab::execute(arm, "圆弧中心");

    std::vector<geometry_msgs::msg::Pose> waypoints;
    for (double angle = 0; angle < 2 * std::acos(-1.0); angle += 0.015) {
      auto waypoint = target;
      waypoint.position.y = 0.1 * std::cos(angle);
      waypoint.position.z = target.position.z + 0.1 * std::sin(angle);
      waypoints.push_back(waypoint);
    }
    arm.setStartStateToCurrentState();
    moveit_msgs::msg::RobotTrajectory trajectory;
    double fraction = 0.0;
    for (int attempt = 0; fraction < 1.0 && attempt < 100; ++attempt) {
      moveit_lab::require(moveit_lab::running(), "Planning interrupted");
      fraction = arm.computeCartesianPath(waypoints, 0.01, 0.0, trajectory, true);
    }
    moveit_lab::require(fraction >= 1.0, "Cartesian planning incomplete: " + std::to_string(fraction));
    // Humble's Cartesian service does not apply the MoveGroup scaling setting.
    for (auto& point : trajectory.joint_trajectory.points) {
      const double seconds = rclcpp::Duration(point.time_from_start).seconds();
      point.time_from_start = rclcpp::Duration::from_seconds(seconds / 0.5);
      for (auto& velocity : point.velocities) velocity *= 0.5;
      for (auto& acceleration : point.accelerations) acceleration *= 0.25;
    }
    moveit_lab::require(static_cast<bool>(moveit_lab::execute_plan(arm, trajectory)), "Cartesian execution failed");
    RCLCPP_INFO(node->get_logger(), "圆弧路径规划成功，覆盖率: %.6f", fraction);
    moveit_lab::require(arm.setNamedTarget("Home"), "Missing Home target");
    moveit_lab::execute(arm, "Home");
  });
}
```

圆弧包含 419 个采样点；计算阶段机械臂保持静止，等待覆盖率达到 1.0 后才执行。当前 Humble 接口不会将 MoveGroup 的速度比例应用到笛卡尔结果，因此执行前同步调整时间戳、速度和加速度，使该段采用示例规定的 0.5 速度比例；路径点不变。

在 COM260 终端运行：

```bash
source ~/.config/ros2-course-com260-ch28-ch29/env.bash
ros2 run moveit_cartesian_cpp cartesian_arc \
  --ros-args --params-file ~/.config/ros2-course-com260-ch28-ch29/moveit-client.yaml
```

圆心为 `(0.4, 0, 0.35)` m，半径 0.10 m，角度步长 0.015 rad，插值步长 0.01 m。

![圆弧路径的实际关节运动](../lab_manuals_k3_com260_kit/images/ch28/arc.png)

![圆弧路径的实际关节运动片段](../lab_manuals_k3_com260_kit/images/ch28/arc.gif)

[完整录像](../lab_manuals_k3_com260_kit/images/ch28/arc.mp4) · [终端记录](../lab_manuals_k3_com260_kit/images/ch28/arc.cast)。GIF 为原速运动片段，完整过程见录像。

![Gazebo 中的圆弧运动](../lab_manuals_k3_com260_kit/images/ch28/arc-gazebo.png)

![Gazebo 中的圆弧运动片段](../lab_manuals_k3_com260_kit/images/ch28/arc-gazebo.gif)

[完整录像](../lab_manuals_k3_com260_kit/images/ch28/arc-gazebo.mp4)。GIF 为原速运动片段，完整过程见录像。

### 28.1.3 S形曲线规划

除了直线和圆弧，还可以生成S形、锯齿形等复杂路径：

```cpp
#include <cmath>
#include <moveit_cartesian_cpp/paths.hpp>

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "curve_paths", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    const auto start = cartesian::pose(0.4, 0, 0.35);
    cartesian::move(arm, start, "S 形起点");
    std::vector<geometry_msgs::msg::Pose> points;
    for (int i = 0; i < 20; ++i) {
      const double t = i / 20.0;
      points.push_back(cartesian::pose(start.position.x + t * 0.1,
        start.position.y + 0.05 * std::sin(t * 4 * std::acos(-1.0)), start.position.z));
    }
    cartesian::follow(arm, points);
    cartesian::move(arm, start, "锯齿形起点");
    points.clear();
    for (int i = 0; i < 4; ++i) {
      const int direction = i % 2 == 0 ? 1 : -1;
      for (int j = 0; j < 10; ++j) {
        const double t = j / 10.0;
        points.push_back(cartesian::pose(start.position.x + i * 0.02 + t * 0.02,
          start.position.y + direction * 0.08 * t, start.position.z));
      }
    }
    cartesian::follow(arm, points);
    cartesian::home(arm);
  });
}
```

在 COM260 终端运行：

```bash
source ~/.config/ros2-course-com260-ch28-ch29/env.bash
ros2 run moveit_cartesian_cpp curve_paths \
  --ros-args --params-file ~/.config/ros2-course-com260-ch28-ch29/moveit-client.yaml
```

![S 形与锯齿形路径](../lab_manuals_k3_com260_kit/images/ch28/curves.png)

![S 形与锯齿形路径片段](../lab_manuals_k3_com260_kit/images/ch28/curves.gif)

[完整录像](../lab_manuals_k3_com260_kit/images/ch28/curves.mp4) · [终端记录](../lab_manuals_k3_com260_kit/images/ch28/curves.cast)。GIF 为原速运动片段，完整过程见录像。

### 28.1.4 官方要点——官方笛卡尔路径教程：computeCartesianPath 的三个参数

> 本节内容综合翻译自 MoveIt 2 官方文档（moveit.picknik.ai 的 Cartesian Path、Planning Scene 与 Motion Planning Pipeline 教程）、OMPL 官方文档（ompl.kavrakilab.org）与 PickNik Academy 培训课程，另参考 The Construct 的 MoveIt 避障课程与 Robotics Back-End 的规划场景实战教程。原文均为英文，此处为中文编译，供课后巩固与进阶阅读。

MoveIt 官方 Cartesian Path Tutorial 明确了 `computeCartesianPath` 的三个决定性参数：`eef_step`（末端插值步长，官方建议 0.01 m 量级，过大会跳过碰撞）、`jump_threshold`（关节空间跳变阈值，用于拒绝解臂形变附近的"假直线"，设 0 表示禁用检测）与 `avoid_collisions`（是否在插值中逐点做碰撞检查）。官方特别强调返回值 fraction（成功插值的 waypoint 比例）必须达到 1.0（或显式接受的阈值）才可执行——练习第 1 题的"正方形四边"要用四次直线笛卡尔段而非一个 waypoint 列表直接到位，每次转弯处规划器会自然停顿重算。

## 28.2 位姿约束

### 28.2.1 路径约束类型

MoveIt2支持在规划过程中添加各种约束，确保路径满足特定要求：

| 约束类型 | 说明 | 适用场景 |
|---------|------|---------|
| PositionConstraint | 位置约束 | 限制末端位置范围 |
| OrientationConstraint | 姿态约束 | 保持末端姿态 |
| JointConstraint | 关节约束 | 限制特定关节角度 |
| VisibilityConstraint | 可见性约束 | 目标必须在视野内 |

### 28.2.2 添加位姿约束

```cpp
#include <moveit_scene_cpp/scene.hpp>
#include <moveit_msgs/msg/constraints.hpp>

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "constrained_planner", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    auto target = cartesian::pose(0.4, 0.1, 0.15);
    target.orientation.w = 0; target.orientation.x = 1;
    cartesian::move(arm, target, "约束运动起点");
    moveit_msgs::msg::PositionConstraint position;
    position.header.frame_id = "base_link"; position.link_name = course_scene::tip; position.weight = 1;
    course_scene::Primitive sphere; sphere.type = sphere.SPHERE; sphere.dimensions = {0.3};
    position.constraint_region.primitives = {sphere};
    position.constraint_region.primitive_poses = {cartesian::pose(0.3, 0, 0.2)};
    moveit_msgs::msg::Constraints constraints;
    const auto follow = [&](const char* description) {
      arm.setStartStateToCurrentState();
      moveit_msgs::msg::RobotTrajectory trajectory;
      const auto fraction = arm.computeCartesianPath(
        {target}, 0.01, 0.0, trajectory, arm.getPathConstraints(), true);
      moveit_lab::require(fraction >= 1.0, "Constrained path incomplete");
      moveit_lab::require(static_cast<bool>(moveit_lab::execute_plan(arm, trajectory)),
                          "Constrained execution failed");
      std::cout << description << ": coverage=" << fraction << std::endl;
      rclcpp::sleep_for(std::chrono::seconds(1));
    };
    constraints.position_constraints = {position};
    arm.setPathConstraints(constraints);
    target.position.y += 0.02;
    follow("球形位置约束");
    arm.clearPathConstraints();

    moveit_msgs::msg::OrientationConstraint orientation;
    orientation.header.frame_id = "base_link"; orientation.link_name = course_scene::tip;
    orientation.orientation = target.orientation; orientation.weight = 1;
    orientation.absolute_x_axis_tolerance = 0.1;
    orientation.absolute_y_axis_tolerance = 0.1;
    orientation.absolute_z_axis_tolerance = 0.1;
    constraints.position_constraints.clear(); constraints.orientation_constraints = {orientation};
    arm.setPathConstraints(constraints);
    target.position.z += 0.02;
    follow("向下姿态约束");
    arm.clearPathConstraints();

    moveit_msgs::msg::JointConstraint joint;
    joint.joint_name = "arm_1_joint"; joint.position = arm.getCurrentJointValues().at(0);
    joint.tolerance_above = 0.1; joint.tolerance_below = 0.1; joint.weight = 1;
    constraints.orientation_constraints.clear(); constraints.joint_constraints = {joint};
    arm.setPathConstraints(constraints);
    target.position.z += 0.02;
    follow("关节约束");
    arm.clearPathConstraints();
    cartesian::home(arm);
  });
}
```

示例依次添加位置、姿态和关节约束；每段结束后清除约束，再执行下一段。

在 COM260 终端运行：

```bash
source ~/.config/ros2-course-com260-ch28-ch29/env.bash
ros2 run moveit_scene_cpp constrained_planner \
  --ros-args --params-file ~/.config/ros2-course-com260-ch28-ch29/moveit-client.yaml
```

原示例定义约束而未给定运动目标。本程序在原球形区域内，从 `(0.40,0.10,0.15)` 开始依次执行 0.02 m 位移，用带 `path_constraints` 的笛卡尔接口逐点检查约束；球心、半径、向下姿态及 0.1 rad 容差保持原值。每种约束使用后均清除。

![位置、姿态和关节约束运动](../lab_manuals_k3_com260_kit/images/ch28/constraints.png)

![位置、姿态和关节约束运动片段](../lab_manuals_k3_com260_kit/images/ch28/constraints.gif)

[完整录像](../lab_manuals_k3_com260_kit/images/ch28/constraints.mp4) · [终端记录](../lab_manuals_k3_com260_kit/images/ch28/constraints.cast)。GIF 为原速运动片段，完整过程见录像。

### 28.2.3 关节约束

```cpp
moveit_msgs::msg::JointConstraint joint;
joint.joint_name = "arm_1_joint";
joint.position = arm.getCurrentJointValues().at(0);
joint.tolerance_above = joint.tolerance_below = 0.1;
joint.weight = 1.0;
moveit_msgs::msg::Constraints constraints;
constraints.joint_constraints = {joint};
arm.setPathConstraints(constraints);
// 执行受约束的规划后清除。
arm.clearPathConstraints();
```

### 28.2.4 官方要点——位姿约束与圆弧轨迹的官方做法

对练习第 2 题的圆弧轨迹，官方文档给出的标准方案是"密集 waypoint + 位姿约束"：在应用层按参数方程生成圆弧上的采样位姿（每段 0.005~0.01 rad），逐次调用笛卡尔规划；或改用 `MotionPlanRequest` 的 `path_constraints`（方向约束 tolerance）让优化型规划器在连续空间内保持姿态。官方文档提醒：笛卡尔路径是"直线插值 + 校验"而非"带约束的求解"，因此圆弧越细越接近真实弧线——这也是 The Construct 课程中"画圆"练习的核心结论。

## 28.3 规划场景与障碍物

### 28.3.1 PlanningSceneInterface

MoveIt2通过规划场景接口提供场景更新API，包括添加、移除、附着物体等操作。

MoveIt2规划场景涉及三个关键概念：**CollisionObject**（规划场景中的碰撞物体，包括盒体、球体、圆柱体与网格模型）、**AttachedCollisionObject**（附着在机械臂上的物体）与**PlanningScene**（完整的规划场景消息）。

### 28.3.2 添加障碍物

```cpp
#include <moveit_scene_cpp/scene.hpp>

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "obstacle_demo", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    arm.setGoalPositionTolerance(0.02); arm.setGoalOrientationTolerance(0.03);
    cartesian::home(arm);
    course_scene::Scene scene(node);
    scene.box("table", 0, 0, -0.005, {1, 1.2, 0.01});
    scene.add(course_scene::object("sphere_obs", course_scene::Primitive::SPHERE,
      {0.12}, cartesian::pose(0.3, 0.15, 0.12)));
    scene.box("box_obs", 0.3, -0.15, 0.2, {0.25, 0.05, 0.4});
    moveit_msgs::msg::PlanningScene colors; colors.is_diff = true;
    const auto color = [&](const std::string& id, float red, float green, float blue) {
      moveit_msgs::msg::ObjectColor item; item.id = id;
      item.color.r = red; item.color.g = green; item.color.b = blue; item.color.a = 1;
      colors.object_colors.push_back(item);
    };
    color("table", 0.6, 0.4, 0.2);
    color("sphere_obs", 0.8, 0, 0.9);
    color("box_obs", 0.8, 0.8, 0);
    moveit_lab::require(scene.api.applyPlanningScene(colors), "Cannot set obstacle colors");
    // COM260: keep the target behind the box within the reachable region.
    auto target = cartesian::pose(0.30, -0.25, 0.25);
    target.orientation.w = 0; target.orientation.x = 1;
    moveit_lab::require(arm.setPoseTarget(target), "Invalid obstacle target");
    moveit_lab::MoveGroup::Plan plan;
    bool planned = false;
    for (int attempt = 0; attempt < 5 && !planned; ++attempt) {
      moveit_lab::require(moveit_lab::running(), "Planning interrupted");
      arm.setStartStateToCurrentState();
      planned = static_cast<bool>(arm.plan(plan));
    }
    moveit_lab::require(planned, "All five obstacle planning attempts failed");
    moveit_lab::require(static_cast<bool>(moveit_lab::execute_plan(arm, plan)), "Execution failed");
    std::cout << "绕过球体和盒体\n";
    rclcpp::sleep_for(std::chrono::seconds(2));
  });
}
```

在 COM260 终端运行：

```bash
source ~/.config/ros2-course-com260-ch28-ch29/env.bash
ros2 run moveit_scene_cpp obstacle_demo \
  --ros-args --params-file ~/.config/ros2-course-com260-ch28-ch29/moveit-client.yaml
```

COM260 将避障目标从 `(0.25,-0.35,0.25)` 调整为 `(0.30,-0.25,0.25)`，仍位于盒体后侧。桌子、球体、盒体的尺寸与位置，末端向下姿态，以及位置 0.02 m、姿态 0.03 rad 容差保持原值。随机规划最多尝试 5 次，仅执行通过最终碰撞检查的轨迹；全部失败则退出。

![桌面、球体和盒体避障](../lab_manuals_k3_com260_kit/images/ch28/obstacles.png)

![桌面、球体和盒体避障片段](../lab_manuals_k3_com260_kit/images/ch28/obstacles.gif)

[完整录像](../lab_manuals_k3_com260_kit/images/ch28/obstacles.mp4) · [终端记录](../lab_manuals_k3_com260_kit/images/ch28/obstacles.cast)。GIF 为原速运动片段，完整过程见录像。

### 28.3.3 物体附着与分离

当机械臂抓取物体后，需要将物体附着到末端执行器上，使MoveIt2在规划时考虑该物体的碰撞体积：

```cpp
#include <moveit_scene_cpp/scene.hpp>

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "attach_demo", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    cartesian::home(arm);
    course_scene::Scene scene(node);
    scene.add(course_scene::object("tool", course_scene::Primitive::BOX,
      {0.04, 0.04, 0.1}, cartesian::pose(0, 0, 0.05), course_scene::tip));
    scene.attach("tool");
    cartesian::move(arm, cartesian::pose(0.4, 0, 0.35), "携带附着物运动");
    cartesian::home(arm);
    scene.detach("tool");
    rclcpp::sleep_for(std::chrono::seconds(2));
  });
}
```

在 COM260 终端运行：

```bash
source ~/.config/ros2-course-com260-ch28-ch29/env.bash
ros2 run moveit_scene_cpp attach_demo \
  --ros-args --params-file ~/.config/ros2-course-com260-ch28-ch29/moveit-client.yaml
```

![工具附着、携带与分离](../lab_manuals_k3_com260_kit/images/ch28/attachment.png)

![工具附着、携带与分离片段](../lab_manuals_k3_com260_kit/images/ch28/attachment.gif)

[完整录像](../lab_manuals_k3_com260_kit/images/ch28/attachment.mp4) · [终端记录](../lab_manuals_k3_com260_kit/images/ch28/attachment.cast)。GIF 为原速运动片段，完整过程见录像。

### 28.3.4 官方要点——规划场景官方 API：物体、附着与八叉树

MoveIt 官方 Planning Scene Tutorial 把 26.3 节的 API 归纳为四个操作：`applyCollisionObjects`（批量添加 box/sphere/cylinder/mesh，含位姿与颜色）、`moveCollisionObject`（平移已存在物体）、`attachObject`（把物体挂到某个连杆，随末端运动）与 `detachObject`（释放回场景）。练习第 4 题的"附着前后差异"在官方教程中有精确对应：附着后物体从环境碰撞体变为机器人的一部分，自碰撞检查会把它与机械臂的接触视为合法（通过 Allowed Collision Matrix 自动放行），因此抓取后的工作空间行为会显著变化。真实深度相机环境则走 octomap 通道（`octomap` 服务自动更新，可用 `octocollision_object` 过滤），本章仿真实例的 `/planning_scene` topic 就是官方标准的监控接口。

## 28.4 避障规划

### 28.4.1 避障规划策略

MoveIt2的避障规划基于以下策略：**碰撞检测**（在规划过程中持续检测机器人与障碍物的碰撞）、**配置空间搜索**（在无碰撞的配置空间中搜索路径）、**安全余量**（通过padding参数设置碰撞安全距离）与**重规划**（环境变化时自动重新规划）。

### 28.4.2 碰撞安全余量设置

```yaml
# 在MoveIt配置中设置碰撞安全余量
collision:
  padding: 0.02       # 全局碰撞安全余量 2cm
  padding_scale: 1.0  # 缩放因子
  max_contacts: 10    # 最大碰撞接触点数
```

上面的 YAML 表示余量参数，不能直接作为本课程 MoveIt 启动参数加载。下面通过 Humble 的 `CollisionEnv::setPadding` 设置 0.02 m 余量，并检查当前场景：

```cpp
#include <moveit/planning_scene/planning_scene.h>
#include <moveit_scene_cpp/scene.hpp>

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "collision_margin", [](const rclcpp::Node::SharedPtr& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    auto state = arm.getCurrentState();
    moveit_lab::require(static_cast<bool>(state), "No current joint state");
    auto client = node->create_client<moveit_msgs::srv::GetPlanningScene>("get_planning_scene");
    moveit_lab::require(client->wait_for_service(std::chrono::seconds(5)), "No planning scene service");
    auto request = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
    using Components = moveit_msgs::msg::PlanningSceneComponents;
    request->components.components = Components::ROBOT_STATE | Components::ROBOT_STATE_ATTACHED_OBJECTS |
      Components::WORLD_OBJECT_GEOMETRY | Components::ALLOWED_COLLISION_MATRIX |
      Components::LINK_PADDING_AND_SCALING | Components::TRANSFORMS | Components::OCTOMAP;
    auto future = client->async_send_request(request);
    moveit_lab::require(future.wait_for(std::chrono::seconds(10)) == std::future_status::ready,
                        "Scene query timed out");
    planning_scene::PlanningScene scene(arm.getRobotModel());
    scene.setPlanningSceneMsg(future.get()->scene);
    scene.getCollisionEnvNonConst()->setPadding(0.02);
    collision_detection::CollisionRequest check; check.contacts = true;
    collision_detection::CollisionResult result;
    scene.checkCollision(check, result, *state);
    std::cout << "padding=0.02 collision=" << result.collision
              << " contacts=" << result.contact_count << std::endl;
  });
}
```

`setPadding(0.02)` 在本地碰撞场景中为机器人增加 0.02 m 余量，检查结果由当前关节状态和场景物体决定。

在 COM260 终端运行：

```bash
source ~/.config/ros2-course-com260-ch28-ch29/env.bash
ros2 run moveit_scene_cpp collision_margin \
  --ros-args --params-file ~/.config/ros2-course-com260-ch28-ch29/moveit-client.yaml
```

![碰撞安全余量检查](../lab_manuals_k3_com260_kit/images/ch28/collision_margin.png)

![碰撞安全余量检查片段](../lab_manuals_k3_com260_kit/images/ch28/collision_margin.gif)

[终端回放](../lab_manuals_k3_com260_kit/images/ch28/collision_margin.mp4) · [终端记录](../lab_manuals_k3_com260_kit/images/ch28/collision_margin.cast)。图像由上述终端记录生成，按原速回放。

### 28.4.3 避障规划完整示例

```cpp
#include <moveit_scene_cpp/scene.hpp>

int main(int argc, char** argv) {
  return moveit_lab::run(argc, argv, "obstacle_avoidance", [](const auto& node) {
    auto arm = moveit_lab::make_group(node, "xarm");
    cartesian::home(arm);
    course_scene::Scene scene(node);
    scene.box("table", 0, 0, -0.01, {0.8, 0.6, 0.02});
    scene.box("left_obstacle", 0.3, -0.2, 0.15, {0.1, 0.1, 0.3});
    scene.box("right_obstacle", 0.3, 0.2, 0.15, {0.1, 0.1, 0.3});
    arm.setPlannerId("RRTConnectkConfigDefault"); arm.setPlanningTime(5);
    moveit_lab::require(arm.setPoseTarget(cartesian::pose(0.4, 0, 0.25)), "Invalid target");
    for (int attempt = 0; attempt < 5; ++attempt) {
      moveit_lab::require(moveit_lab::running(), "Planning interrupted");
      arm.setStartStateToCurrentState();
      moveit_lab::MoveGroup::Plan plan;
      if (!arm.plan(plan)) continue;
      moveit_lab::require(static_cast<bool>(moveit_lab::execute_plan(arm, plan)), "Execution failed");
      std::cout << "避障执行成功" << std::endl;
      rclcpp::sleep_for(std::chrono::seconds(2));
      return;
    }
    throw std::runtime_error("All five obstacle planning attempts failed");
  });
}
```

程序先回到 Home，再生成本节障碍物，避免上一示例的终点与新障碍物重叠。

目标姿态使用单位四元数 `w=1`；全零四元数不是有效姿态。

在 COM260 终端运行：

```bash
source ~/.config/ros2-course-com260-ch28-ch29/env.bash
ros2 run moveit_scene_cpp obstacle_avoidance \
  --ros-args --params-file ~/.config/ros2-course-com260-ch28-ch29/moveit-client.yaml
```

![障碍物场景中的规划与执行](../lab_manuals_k3_com260_kit/images/ch28/avoidance.png)

![障碍物场景中的规划与执行片段](../lab_manuals_k3_com260_kit/images/ch28/avoidance.gif)

[完整录像](../lab_manuals_k3_com260_kit/images/ch28/avoidance.mp4) · [终端记录](../lab_manuals_k3_com260_kit/images/ch28/avoidance.cast)。GIF 为原速运动片段，完整过程见录像。

### 28.4.4 规划场景的可视化

在Rviz中配置MotionPlanning插件，可以实时查看规划场景：

```
Rviz MotionPlanning 插件配置：
- PlanningScene Topic: /planning_scene
- Robot Description: robot_description
- Planning Group: xarm
- Show Robot Visual: True
- Show Robot Collision: True
- Scene Geometry: Show All
```

### 28.4.5 官方要点——狭窄通道：OMPL 官方的规划器建议

练习第 5 题的狭窄通道是 OMPL 官方文档反复强调的经典难题（narrow passage problem）：RRTConnect 在开阔空间几乎必成，但两侧树都难以穿过窄缝；PRM/EST 这类基于"采样扩散"的算法在通道内布点效率更低，官方文档建议在受限空间中改用带目标的采样策略或对称连接（Symmetric Connect）类规划器，并配合 `link_padding`/`link_scale`（26.4 节的安全余量）做"缩放通过"的调参——先用小 padding 规划成功再逐步加大验证。PickNik Academy 的避障课程演示了用 benchmark 工具把成功率-时间曲线量化成表格的方法，与本章练习要求的"比较成功率"完全一致。

## 课后练习

1. 编写笛卡尔路径规划程序，使末端执行器沿正方形的四条边运动（边长0.1米），回到起点。

2. 编写圆弧轨迹规划程序，使末端在水平面内画一个完整的圆形。

3. 在规划场景中添加三个不同形状的障碍物（盒体、球体、圆柱体），规划一条从起点到终点的避障路径。

4. 编写程序，将物体附着到末端执行器后规划运动，再分离物体，比较附着前后的规划行为差异。

5. 设计一个包含狭窄通道的避障场景，测试不同规划器（RRTConnect、PRM、EST）通过狭窄通道的成功率。

---

## 仿真结合实例：xArm RViz 规划场景中的笛卡尔路径

### 目标与知识点对应

使用 xArm6 的 MoveIt2/RViz 规划场景，添加碰撞物体并用本章的笛卡尔路径代码生成末端 waypoint，观察路径约束和碰撞检测的作用。

### 运行步骤

```bash
source ~/.config/ros2-course-com260-ch28-ch29/env.bash
ros2 run moveit_cartesian_lab_cpp beeline_demo \
  --ros-args --params-file ~/.config/ros2-course-com260-ch28-ch29/moveit-client.yaml
```

在 RViz MotionPlanning 中查看 Planning Scene。程序已使用 `xarm` 规划组和 `gripper_centor_link` 末端；添加障碍物的完整操作见[实验手册开头](../lab_manuals_k3_com260_kit/ch18_lab.md#xarm-规划场景与碰撞物体)。观察障碍物、执行结果和实际关节运动。

```bash
source ~/.config/ros2-course-com260-ch28-ch29/env.bash
ros2 topic echo /joint_states sensor_msgs/msg/JointState --once
```

![三角形路径实际执行](../lab_manuals_k3_com260_kit/images/ch28/triangle.png)

![三角形路径实际执行片段](../lab_manuals_k3_com260_kit/images/ch28/triangle.gif)

[完整录像](../lab_manuals_k3_com260_kit/images/ch28/triangle.mp4) · [终端记录](../lab_manuals_k3_com260_kit/images/ch28/triangle.cast)。GIF 为原速运动片段，完整过程见录像。

![三角形顶点的逐点规划运动](../lab_manuals_k3_com260_kit/images/ch28/triangle-joint.png)

![三角形顶点的逐点规划运动片段](../lab_manuals_k3_com260_kit/images/ch28/triangle-joint.gif)

[完整录像](../lab_manuals_k3_com260_kit/images/ch28/triangle-joint.mp4) · [终端记录](../lab_manuals_k3_com260_kit/images/ch28/triangle-joint.cast)。GIF 为原速运动片段，完整过程见录像。

### 源码与边界

实验参考代码位于 [moveit_cartesian_lab_cpp](../src_k3_com260_kit/moveit_cartesian_lab_cpp/README.md)，规划配置位于 `src_k3_com260_kit/xarm_moveit_config/config/`，RViz 配置位于 `src_k3_com260_kit/moveit_scene_cpp/config/cartesian.rviz`。

笛卡尔覆盖率为 1.0 后才执行轨迹；规划失败时先检查目标姿态、可达范围和场景中的障碍物。



学习材料：
- MoveIt 2 官方文档 —— Cartesian Path、Planning Scene 与 Motion Planning Pipeline 教程：https://moveit.picknik.ai/
- OMPL 官方文档 —— 规划器与 benchmark：https://ompl.kavrakilab.org/
- PickNik Academy —— MoveIt 官方培训课程：https://academy.picknik.ai/
- The Construct —— MoveIt 避障课程：https://www.theconstructsim.com/
- Robotics Back-End —— 规划场景实战教程：https://roboticsbackend.com/

## 结束运行

先在 COM260 终端停止订阅或服务程序，等待机械臂停止，再在 x86 宿主机终端执行：

```bash
cd ~/ROS2_RISCV_COM260_CH28_CH29
bash course_support/k3_com260_kit/scripts/x86-ch28-ch29.bash stop ch28-moveit
```

![运动中取消与停车](../lab_manuals_k3_com260_kit/images/ch28/cancel.png)

![运动中取消与停车片段](../lab_manuals_k3_com260_kit/images/ch28/cancel.gif)

[完整录像](../lab_manuals_k3_com260_kit/images/ch28/cancel.mp4) · [终端记录](../lab_manuals_k3_com260_kit/images/ch28/cancel.cast)。GIF 为原速运动片段，完整过程见录像。
