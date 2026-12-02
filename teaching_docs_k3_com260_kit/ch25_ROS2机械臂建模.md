# 第25章 ROS2机械臂建模

> **课程**：ROS 2 C++17 编程（COM260 Kit / Humble）  
> **章节**：第25章  
> **课时**：2 课时（90 分钟）  
> **教学方式**：讲授 + 演示  

先完成[公共环境](../lab_manuals_k3_com260_kit/ch00_common_setup.md#ch25)。配套练习见[第16章实验指导书](../lab_manuals_k3_com260_kit/ch16_lab.md)。

---

## 学习目标

本章学习目标包括：掌握URDF和Xacro建模方法，理解SRDF语义描述文件的结构，学会在Rviz中可视化机械臂模型，掌握3D模型导入与整合方法。

## 25.1 URDF建模基础

### 25.1.1 URDF概述

URDF（Unified Robot Description Format，统一机器人描述格式）是ROS2中标准的机器人模型描述格式。它基于XML规范，用于描述机器人的运动学、动力学和几何信息。

URDF的核心结构将机器人建模为由连杆（Link）和关节（Joint）组成的树状结构，其中连杆（Link）描述刚体的外观和物理属性，关节（Joint）描述连杆之间的连接和相对运动关系。

URDF文件的基本结构：

```xml
<?xml version="1.0"?>
<robot name="my_arm">
    <!-- 定义底座 -->
    <link name="base_link">
        <visual>
            <geometry>
                <cylinder length="0.18" radius="0.1"/>
            </geometry>
            <material name="yellow">
                <color rgba="1 1 0 1"/>
            </material>
        </visual>
    </link>

    <!-- 定义关节 -->
    <joint name="joint1" type="revolute">
        <parent link="base_link"/>
        <child link="link1"/>
        <origin xyz="0 0 0.18" rpy="0 0 0"/>
        <axis xyz="0 0 1"/>
        <limit effort="300" velocity="0.6" lower="-2.96" upper="2.96"/>
    </joint>

    <link name="link1">
        <visual>
            <geometry>
                <box size="0.1 0.06 0.2"/>
            </geometry>
            <material name="blue">
                <color rgba="0 0 1 1"/>
            </material>
        </visual>
    </link>
</robot>
```

### 25.1.2 link元素详解

`<link>`元素描述连杆的外观和物理属性，包含三个核心子元素：

**visual（视觉属性）**：

```xml
<link name="arm_link1">
    <visual>
        <origin xyz="0 0 0.1" rpy="0 0 0"/>
        <geometry>
            <box size="0.1 0.06 0.2"/>
        </geometry>
        <material name="blue">
            <color rgba="0 0 1 1"/>
        </material>
    </visual>
</link>
```

**collision（碰撞属性）**：用于碰撞检测的简化模型，可与visual形状不同：

```xml
<link name="arm_link1">
    <collision>
        <origin xyz="0 0 0.1" rpy="0 0 0"/>
        <geometry>
            <box size="0.1 0.06 0.2"/>
        </geometry>
    </collision>
</link>
```

**inertial（惯性属性）**：用于动力学仿真：

```xml
<link name="arm_link1">
    <inertial>
        <origin xyz="0 0 0.09" rpy="0 0 0"/>
        <mass value="1.0"/>
        <inertia ixx="0.0052" ixy="0" ixz="0"
                 iyy="0.0052" iyz="0" izz="0.005"/>
    </inertial>
</link>
```

### 25.1.3 joint元素详解

`<joint>`元素描述连杆之间的连接关系：

**关节类型**：

| 类型 | 说明 | 自由度 | 示例 |
|------|------|--------|------|
| revolute | 旋转关节（有限位） | 1 | 机械臂关节 |
| continuous | 连续旋转关节 | 1 | 车轮 |
| prismatic | 滑动关节 | 1 | 夹爪 |
| fixed | 固定连接 | 0 | 底座 |
| floating | 浮动连接 | 6 | 自由物体 |
| planar | 平面运动 | 3 | AGV底盘 |

**关节属性**：

```xml
<joint name="joint1" type="revolute">
    <parent link="base_link"/>            <!-- 父连杆 -->
    <child link="link1"/>                 <!-- 子连杆 -->
    <origin xyz="0 0 0.18" rpy="0 0 0"/> <!-- 相对位姿 -->
    <axis xyz="0 0 1"/>                   <!-- 关节轴线方向 -->
    <limit effort="300" velocity="0.6"    <!-- 运动限制 -->
           lower="-2.96" upper="2.96"/>
    <dynamics damping="50" friction="1"/> <!-- 动力学属性 -->
    <mimic joint="joint2" multiplier="1" offset="0"/> <!-- 模仿关节 -->
    <safety_controller soft_lower_limit="-2.85"        <!-- 安全限制 -->
                       soft_upper_limit="2.85"
                       k_position="100"/>
</joint>
```

## 25.2 六自由度机械臂URDF建模

### 25.2.1 创建功能包

```bash
# x86 宿主机终端：启动空工作容器并进入
cd ~/ROS2_RISCV_COM260_CH24_CH25
bash course_support/k3_com260_kit/scripts/x86-ch24-ch25.bash start-workspace ch25
bash course_support/k3_com260_kit/scripts/x86-ch24-ch25.bash exec ch25 bash

# 以下命令在容器终端执行
mkdir -p /workspace/ch25_student_ws/src
cd /workspace/ch25_student_ws/src
ros2 pkg create arm_description --build-type ament_cmake
cd arm_description
mkdir -p urdf launch rviz meshes config
```

将下方模型分别保存到指定文件。资源包使用以下 `CMakeLists.txt` 安装模型和启动文件：

```cmake
cmake_minimum_required(VERSION 3.8)
project(arm_description)
find_package(ament_cmake REQUIRED)
install(DIRECTORY urdf launch rviz config meshes DESTINATION share/${PROJECT_NAME})
ament_package()
```

### 25.2.2 完整六自由度机械臂URDF

保存为 `urdf/six_dof_arm.urdf`。

```xml
<?xml version="1.0"?>
<robot name="six_dof_arm">
    <!-- 底座 -->
    <link name="base_link">
        <visual>
            <origin rpy="0 0 0" xyz="0 0 0.045"/>
            <geometry>
                <cylinder length="0.09" radius="0.08"/>
            </geometry>
            <material name="gray">
                <color rgba="0.5 0.5 0.5 1"/>
            </material>
        </visual>
        <collision>
            <origin rpy="0 0 0" xyz="0 0 0.045"/>
            <geometry>
                <cylinder length="0.09" radius="0.08"/>
            </geometry>
        </collision>
        <inertial>
            <mass value="2.0"/>
            <inertia ixx="0.01" ixy="0" ixz="0"
                     iyy="0.01" iyz="0" izz="0.01"/>
        </inertial>
    </link>

    <!-- 关节1：腰部旋转 -->
    <joint name="joint1" type="revolute">
        <parent link="base_link"/>
        <child link="link1"/>
        <origin rpy="0 0 0" xyz="0 0 0.09"/>
        <axis xyz="0 0 1"/>
        <limit effort="100" velocity="1.0" lower="-3.14" upper="3.14"/>
    </joint>

    <!-- 连杆1 -->
    <link name="link1">
        <visual>
            <geometry>
                <box size="0.06 0.06 0.25"/>
            </geometry>
            <origin rpy="0 0 0" xyz="0 0 0.125"/>
            <material name="blue">
                <color rgba="0 0 1 1"/>
            </material>
        </visual>
        <collision>
            <geometry>
                <box size="0.06 0.06 0.25"/>
            </geometry>
            <origin rpy="0 0 0" xyz="0 0 0.125"/>
        </collision>
        <inertial>
            <mass value="1.5"/>
            <inertia ixx="0.005" ixy="0" ixz="0"
                     iyy="0.005" iyz="0" izz="0.001"/>
        </inertial>
    </link>

    <!-- 关节2：肩部旋转 -->
    <joint name="joint2" type="revolute">
        <parent link="link1"/>
        <child link="link2"/>
        <origin rpy="0 0 0" xyz="0 0 0.25"/>
        <axis xyz="0 1 0"/>
        <limit effort="100" velocity="1.0" lower="-2.09" upper="2.09"/>
    </joint>

    <!-- 连杆2 -->
    <link name="link2">
        <visual>
            <geometry>
                <box size="0.06 0.06 0.25"/>
            </geometry>
            <origin rpy="0 0 0" xyz="0 0 0.125"/>
            <material name="green">
                <color rgba="0 1 0 1"/>
            </material>
        </visual>
        <collision>
            <geometry>
                <box size="0.06 0.06 0.25"/>
            </geometry>
            <origin rpy="0 0 0" xyz="0 0 0.125"/>
        </collision>
        <inertial>
            <mass value="1.2"/>
            <inertia ixx="0.004" ixy="0" ixz="0"
                     iyy="0.004" iyz="0" izz="0.001"/>
        </inertial>
    </link>

    <!-- 关节3：肘部旋转 -->
    <joint name="joint3" type="revolute">
        <parent link="link2"/>
        <child link="link3"/>
        <origin rpy="0 0 0" xyz="0 0 0.25"/>
        <axis xyz="0 1 0"/>
        <limit effort="100" velocity="1.0" lower="-2.09" upper="2.09"/>
    </joint>

    <!-- 连杆3 -->
    <link name="link3">
        <visual>
            <geometry>
                <box size="0.05 0.05 0.15"/>
            </geometry>
            <origin rpy="0 0 0" xyz="0 0 0.075"/>
            <material name="red">
                <color rgba="1 0 0 1"/>
            </material>
        </visual>
        <collision>
            <geometry>
                <box size="0.05 0.05 0.15"/>
            </geometry>
            <origin rpy="0 0 0" xyz="0 0 0.075"/>
        </collision>
        <inertial>
            <mass value="0.8"/>
            <inertia ixx="0.002" ixy="0" ixz="0"
                     iyy="0.002" iyz="0" izz="0.001"/>
        </inertial>
    </link>

    <!-- 关节4：腕部旋转1 -->
    <joint name="joint4" type="continuous">
        <parent link="link3"/>
        <child link="link4"/>
        <origin rpy="0 0 0" xyz="0 0 0.15"/>
        <axis xyz="0 0 1"/>
        <limit effort="50" velocity="1.0"/>
    </joint>

    <!-- 连杆4 -->
    <link name="link4">
        <visual>
            <geometry>
                <box size="0.04 0.04 0.08"/>
            </geometry>
            <origin rpy="0 0 0" xyz="0 0 0.04"/>
            <material name="yellow">
                <color rgba="1 1 0 1"/>
            </material>
        </visual>
        <collision>
            <geometry>
                <box size="0.04 0.04 0.08"/>
            </geometry>
            <origin rpy="0 0 0" xyz="0 0 0.04"/>
        </collision>
        <inertial>
            <mass value="0.3"/>
            <inertia ixx="0.001" ixy="0" ixz="0"
                     iyy="0.001" iyz="0" izz="0.0005"/>
        </inertial>
    </link>

    <!-- 关节5：腕部旋转2 -->
    <joint name="joint5" type="continuous">
        <parent link="link4"/>
        <child link="link5"/>
        <origin rpy="0 0 0" xyz="0 0 0.08"/>
        <axis xyz="0 1 0"/>
        <limit effort="50" velocity="1.0"/>
    </joint>

    <!-- 连杆5（末端） -->
    <link name="link5">
        <visual>
            <origin rpy="0 0 0" xyz="0 0 0.04"/>
            <geometry>
                <cylinder length="0.08" radius="0.03"/>
            </geometry>
            <material name="gray">
                <color rgba="0.7 0.7 0.7 1"/>
            </material>
        </visual>
        <collision>
            <origin rpy="0 0 0" xyz="0 0 0.04"/>
            <geometry>
                <cylinder length="0.08" radius="0.03"/>
            </geometry>
        </collision>
        <inertial>
            <mass value="0.2"/>
            <inertia ixx="0.0005" ixy="0" ixz="0"
                     iyy="0.0005" iyz="0" izz="0.0001"/>
        </inertial>
    </link>

    <!-- 工具坐标系 -->
    <link name="tool0"/>
    <joint name="joint6" type="fixed">
        <parent link="link5"/>
        <child link="tool0"/>
        <origin rpy="0 0 0" xyz="0 0 0.08"/>
    </joint>
</robot>
```

### 25.2.3 官方要点——ros2_control 官方 URDF 中的硬件描述标签

ros2_control 官方文档规定在 URDF 内嵌入 `<ros2_control>` 块描述硬件接口：`<joint>` 声明 command/state 接口类型（position、velocity、effort），`<hardware>` 声明实现插件——真实机器人用厂商驱动，仿真或调试时用官方 `mock_components`（虚拟硬件，直接把命令回读为状态）与 `gazebo_ros2_control`。官方文档强调：URDF 的 `transmission` 标签是 ros1_control 时代的遗产，ros2_control 不再使用，接口全部由 `<ros2_control>` 块声明——这是许多 ROS 1 迁移项目最常见的坑。本章仿真实例的 `hardware_type:=mock_components` 正是官方推荐的无硬件验证路径。

## 25.3 Xacro建模

### 25.3.1 Xacro简介

Xacro（XML Macros）是URDF的宏语言扩展，提供了变量定义、数学运算、条件判断和宏模板等高级功能，使模型描述更加简洁和可维护。

### 25.3.2 Xacro基本语法

**命名空间和变量**：

```xml
<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro"
       name="six_dof_arm">

    <!-- 定义可配置参数 -->
    <xacro:property name="base_radius" value="0.08"/>
    <xacro:property name="base_height" value="0.09"/>
    <xacro:property name="link1_length" value="0.25"/>
    <xacro:property name="link2_length" value="0.25"/>
    <xacro:property name="link3_length" value="0.15"/>

    <!-- 数学运算 -->
    <xacro:property name="base_origin_z" value="${base_height / 2}"/>
    <xacro:property name="total_height" value="${base_height + link1_length + link2_length + link3_length}"/>
```

**宏定义（Macro）**：

```xml
<!-- 定义连杆宏 -->
<xacro:macro name="link_visual" params="name length color">
    <link name="${name}">
        <visual>
            <origin xyz="0 0 ${length/2}" rpy="0 0 0"/>
            <geometry>
                <box size="0.06 0.06 ${length}"/>
            </geometry>
            <material name="${color}">
                <color rgba="${color}"/>
            </material>
        </visual>
        <collision>
            <origin xyz="0 0 ${length/2}" rpy="0 0 0"/>
            <geometry>
                <box size="0.06 0.06 ${length}"/>
            </geometry>
        </collision>
        <inertial>
            <mass value="${length * 5}"/>
            <inertia ixx="${length * 0.01}" ixy="0" ixz="0"
                     iyy="${length * 0.01}" iyz="0" izz="${length * 0.005}"/>
        </inertial>
    </link>
</xacro:macro>

<!-- 使用宏 -->
<xacro:link_visual name="link1" length="${link1_length}" color="1 0 0 1"/>
<xacro:link_visual name="link2" length="${link2_length}" color="0 1 0 1"/>
```

**条件判断**：

```xml
<xacro:if value="${use_gripper}">
    <!-- 包含夹爪 -->
    <xacro:include filename="gripper.xacro"/>
</xacro:if>
```

**循环生成**：

```xml
<xacro:macro name="joint_limit" params="joint_name lower upper">
    <limit effort="100" velocity="1.0"
           lower="${lower}" upper="${upper}"/>
</xacro:macro>

<!-- 在关节中使用 -->
<joint name="joint2" type="revolute">
    <xacro:joint_limit joint_name="joint2"
                       lower="${-pi*2/3}" upper="${pi*2/3}"/>
</joint>
```

### 25.3.3 使用Xacro重构URDF

保存为 `urdf/six_dof_arm.xacro`。

将前面的URDF模型用Xacro重构，可大幅减少重复代码：

```xml
<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro"
       name="six_dof_arm">

    <xacro:property name="pi" value="3.14159265359"/>

    <!-- 可配置参数 -->
    <xacro:property name="base_radius" value="0.08"/>
    <xacro:property name="link_width" value="0.06"/>
    <xacro:property name="link1_len" value="0.25"/>
    <xacro:property name="link2_len" value="0.25"/>
    <xacro:property name="link3_len" value="0.15"/>

    <!-- 颜色定义 -->
    <material name="blue">
        <color rgba="0 0 1 1"/>
    </material>
    <material name="green">
        <color rgba="0 1 0 1"/>
    </material>
    <material name="red">
        <color rgba="1 0 0 1"/>
    </material>

    <!-- 连杆宏 -->
    <xacro:macro name="create_link" params="name length color_name">
        <link name="${name}">
            <visual>
                <origin xyz="0 0 ${length/2}"/>
                <geometry>
                    <box size="${link_width} ${link_width} ${length}"/>
                </geometry>
                <material name="${color_name}"/>
            </visual>
            <collision>
                <origin xyz="0 0 ${length/2}"/>
                <geometry>
                    <box size="${link_width} ${link_width} ${length}"/>
                </geometry>
            </collision>
            <inertial>
                <mass value="${length * 5}"/>
                <inertia ixx="${0.001 * length * 10}" ixy="0" ixz="0"
                         iyy="${0.001 * length * 10}" iyz="0" izz="${0.001}"/>
            </inertial>
        </link>
    </xacro:macro>

    <!-- 旋转关节宏 -->
    <xacro:macro name="create_revolute_joint"
                 params="name parent child axis origin_xyz lower upper">
        <joint name="${name}" type="revolute">
            <parent link="${parent}"/>
            <child link="${child}"/>
            <origin xyz="${origin_xyz}" rpy="0 0 0"/>
            <axis xyz="${axis}"/>
            <limit effort="100" velocity="1.0"
                   lower="${lower}" upper="${upper}"/>
        </joint>
    </xacro:macro>

    <!-- 底座 -->
    <link name="base_link">
        <visual>
            <origin xyz="0 0 ${base_radius/2}"/>
            <geometry>
                <cylinder length="${base_radius + 0.01}"
                          radius="${base_radius}"/>
            </geometry>
            <material name="gray">
                <color rgba="0.5 0.5 0.5 1"/>
            </material>
        </visual>
    </link>

    <!-- 关节1 -->
    <xacro:create_revolute_joint
        name="joint1" parent="base_link" child="link1"
        axis="0 0 1" origin_xyz="0 0 ${base_radius}"
        lower="${-pi}" upper="${pi}"/>

    <!-- 连杆1 -->
    <xacro:create_link name="link1" length="${link1_len}" color_name="blue"/>

    <!-- 关节2 -->
    <xacro:create_revolute_joint
        name="joint2" parent="link1" child="link2"
        axis="0 1 0" origin_xyz="0 0 ${link1_len}"
        lower="${-pi*2/3}" upper="${pi*2/3}"/>

    <!-- 连杆2 -->
    <xacro:create_link name="link2" length="${link2_len}" color_name="green"/>

    <!-- 关节3 -->
    <xacro:create_revolute_joint
        name="joint3" parent="link2" child="link3"
        axis="0 1 0" origin_xyz="0 0 ${link2_len}"
        lower="${-pi*2/3}" upper="${pi*2/3}"/>

    <!-- 连杆3 -->
    <xacro:create_link name="link3" length="${link3_len}" color_name="red"/>
</robot>
```

### 25.3.4 官方要点——ROS 2 官方教程 URDF 基础与 Xacro 宏

> 本节内容综合翻译自 ROS 2 官方文档的 URDF 与 Xacro 教程、MoveIt 官方 Setup Assistant 文档以及 ros2_control 官方文档，另参考 The Construct 的机械臂建模课程与 Robotics Back-End 的 URDF 建模教程。原文均为英文，此处为中文编译，供课后巩固与进阶阅读。

ROS 2 官方 URDF 教程是练习第 1-2 题的权威参考：文档规定 link 的 inertia 单位换算（默认 kg·m²）、joint 的 origin 为父系到子系的变换、`visual`/`collision` 的 geometry 支持 box/cylinder/sphere/mesh 四类，并强调"joint 的 origin 会在父子变换中自动解析为 TF"——这正是上一章 robot_state_publisher 的基础。官方 Xacro 教程则演示了两大机制：属性（`<xacro:property>` 定义长度、颜色等参数，对应练习第 2 题）与宏（`<xacro:macro>` 把重复的 link+joint 对参数化），并特别说明 Xacro 是预处理工具，最终仍展开为纯 URDF——因此调试时可用 `xacro <file> > out.urdf` 先看展开结果。

## 25.4 SRDF语义描述

### 25.4.1 SRDF的作用

SRDF（Semantic Robot Description Format）是对URDF的语义补充，为MoveIt2等高级框架提供额外的语义信息，包括：规划组（Planning Groups）定义关节集合，预设位姿（Named Poses）提供预定义的关节位置，自碰撞对（Collision Pairs）标记不需要碰撞检测的连杆对，末端执行器（End Effectors）定义工具信息，虚拟关节（Virtual Joints）连接机器人与世界坐标系。

### 25.4.2 SRDF文件示例

该示意文件展示规划组、预设位姿与夹爪语义。实际加载时，每个关节和连杆都必须存在于配套 URDF；上面的基础模型没有这组夹爪关节。本章末尾的 xArm 实例提供配套 URDF/SRDF，可用于 MoveIt 显示。

```xml
<?xml version="1.0"?>
<robot name="six_dof_arm">
    <!-- 规划组：定义手臂的所有关节 -->
    <group name="arm_group">
        <joint name="joint1"/>
        <joint name="joint2"/>
        <joint name="joint3"/>
        <joint name="joint4"/>
        <joint name="joint5"/>
        <joint name="joint6"/>
    </group>

    <!-- 规划组：定义夹爪的所有关节 -->
    <group name="gripper">
        <joint name="gripper_left_joint"/>
        <joint name="gripper_right_joint"/>
    </group>

    <!-- 预设位姿 -->
    <group_state name="home" group="arm_group">
        <joint name="joint1" value="0"/>
        <joint name="joint2" value="0"/>
        <joint name="joint3" value="0"/>
        <joint name="joint4" value="0"/>
        <joint name="joint5" value="0"/>
        <joint name="joint6" value="0"/>
    </group_state>

    <group_state name="vertical" group="arm_group">
        <joint name="joint1" value="0"/>
        <joint name="joint2" value="-1.57"/>
        <joint name="joint3" value="1.57"/>
        <joint name="joint4" value="0"/>
        <joint name="joint5" value="1.57"/>
        <joint name="joint6" value="0"/>
    </group_state>

    <!-- 末端执行器 -->
    <end_effector name="gripper_ee"
                  parent_link="link5"
                  parent_group="arm_group"
                  group="gripper"/>

    <!-- 虚拟关节（将机器人连接到世界坐标系） -->
    <virtual_joint name="base_footprint"
                   type="fixed"
                   parent_frame="world"
                   child_link="base_link"/>

    <!-- 自碰撞免检对 -->
    <disable_collisions link1="base_link" link2="link2" reason="Never"/>
    <disable_collisions link1="base_link" link2="link3" reason="Never"/>
    <disable_collisions link1="base_link" link2="link4" reason="Never"/>
    <disable_collisions link1="base_link" link2="link5" reason="Never"/>
    <disable_collisions link1="link1" link2="link4" reason="Adjacent"/>
    <disable_collisions link1="link1" link2="link5" reason="Never"/>
</robot>
```

### 25.4.3 MoveIt2的SRDF使用

MoveIt2通过Setup Assistant工具自动生成SRDF文件。用户也可以在配置包中手动创建或修改SRDF：

```yaml
# MoveIt2配置包的目录结构
generated_moveit_config/
├── config/
│   ├── six_dof_arm.srdf         # SRDF语义描述
│   ├── kinematics.yaml           # 运动学配置
│   ├── joint_limits.yaml         # 关节极限
│   ├── ompl_planning.yaml        # OMPL规划器配置
│   ├── fake_controllers.yaml     # 虚拟控制器
│   └── ros2_controllers.yaml     # 实际控制器
└── launch/
    ├── move_group.launch.py
    ├── planning_context.launch.py
    └── demo.launch.py
```

### 25.4.4 官方要点——MoveIt Setup Assistant 从 URDF 到 SRDF 的工业流程

MoveIt 官方 Setup Assistant 文档是与练习第 3 题对应的标准工作流：加载 URDF → 定义规划组（Planning Group：arm 用 chain，gripper 用 joint 或 link 类型）→ 生成碰撞矩阵（自动检测默认不可碰撞的相邻连杆对）→ 添加预定义位姿（Pre-defined Poses，对应练习中的 home/vertical）→ 配置虚拟关节（Virtual Joint，连接机器人基座与 world）与末端执行器（End Effector 组）。官方文档强调 SRDF 本身不改变模型几何，只携带语义信息（组、位姿、碰撞矩阵），MoveIt 在运行时把 URDF 与 SRDF 合并构造成规划场景（planning scene）。

## 25.5 在Rviz中可视化

### 25.5.1 创建启动文件

在学生包中保存为 `launch/display.launch.py`：

```python
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory("arm_description")
    model = LaunchConfiguration("model")
    description = ParameterValue(Command(["xacro ", model], on_stderr="warn"), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument("model", default_value=os.path.join(share, "urdf", "six_dof_arm.urdf")),
        DeclareLaunchArgument("gui", default_value="true"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": description}], output="screen"),
        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui",
             condition=IfCondition(LaunchConfiguration("gui"))),
        Node(package="rviz2", executable="rviz2",
             arguments=["-d", os.path.join(share, "rviz", "display.rviz")], output="screen"),
    ])
```

### 25.5.2 Xacro版本的启动文件

在学生包中保存为 `launch/display_xacro.launch.py`：

```python
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory("arm_description")
    model = LaunchConfiguration("model")
    description = ParameterValue(Command(["xacro ", model], on_stderr="warn"), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument("model", default_value=os.path.join(share, "urdf", "six_dof_arm.xacro")),
        DeclareLaunchArgument("gui", default_value="true"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": description}], output="screen"),
        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui",
             condition=IfCondition(LaunchConfiguration("gui"))),
        Node(package="rviz2", executable="rviz2",
             arguments=["-d", os.path.join(share, "rviz", "display.rviz")], output="screen"),
    ])
```

### 25.5.3 启动模型可视化

在学生包的 `rviz/display.rviz` 保存以下显示配置：

```yaml
Panels:
  - Class: rviz_common/Displays
    Name: Displays
Visualization Manager:
  Class: ""
  Displays:
    - Class: rviz_default_plugins/Grid
      Name: Grid
      Enabled: true
      Cell Size: 0.1
    - Class: rviz_default_plugins/RobotModel
      Name: RobotModel
      Enabled: true
      Description Source: Topic
      Description Topic:
        Value: /robot_description
        Durability Policy: Transient Local
    - Class: rviz_default_plugins/TF
      Name: TF
      Enabled: true
      Show Names: true
      Marker Scale: 0.12
  Global Options:
    Fixed Frame: base_link
    Background Color: 48; 48; 48
  Views:
    Current:
      Class: rviz_default_plugins/Orbit
      Distance: 2
      Focal Point:
        X: 0
        Y: 0
        Z: 0.4
      Pitch: 0.4
      Yaw: 0.8
Window Geometry:
  Width: 1100
  Height: 800
```

```bash
# x86 容器终端
cd /workspace/ch25_student_ws
colcon build --packages-select arm_description --symlink-install
source install/setup.bash
ros2 launch arm_description display.launch.py
# 观察后按 Ctrl+C，再显示 Xacro 模型
ros2 launch arm_description display_xacro.launch.py
```

用关节滑块观察各关节的转动方向，查看 RobotModel 和 TF。两个模型分别加载：URDF 示例含 5 个活动关节及固定的 `joint6`；Xacro 示例只展开了前三个活动关节。不要将两者当作相同的六轴模型。保持 Xacro 模型运行，继续在另一个终端完成下一节检查。

![URDF 滑块控制](../lab_manuals_k3_com260_kit/images/ch25/urdf-sliders.png)

[URDF 连续录像](../lab_manuals_k3_com260_kit/images/ch25/urdf-sliders.mp4) · [Xacro 模型截图](../lab_manuals_k3_com260_kit/images/ch25/xacro-sliders.png) · [Xacro 连续录像](../lab_manuals_k3_com260_kit/images/ch25/xacro-sliders.mp4)。

### 25.5.4 命令行工具检查模型

```bash
# x86 另一个宿主机终端
cd ~/ROS2_RISCV_COM260_CH24_CH25
bash course_support/k3_com260_kit/scripts/x86-ch24-ch25.bash exec ch25 bash

# 容器终端，保持模型显示正在运行
source /workspace/ch25_student_ws/install/setup.bash
cd /workspace/ch25_student_ws/src/arm_description/urdf
check_urdf six_dof_arm.urdf
urdf_to_graphiz six_dof_arm.urdf
ros2 topic echo /robot_description std_msgs/msg/String --once \
  --qos-reliability reliable --qos-durability transient_local --qos-depth 1
ros2 run tf2_tools view_frames
```

完成检查后，回到运行模型的终端按 Ctrl+C，关闭 launch 及其窗口。

## 25.6 3D模型导入

### 25.6.1 使用Mesh文件

URDF支持导入3D网格文件（STL、DAE格式）作为连杆的视觉和碰撞模型：

```xml
<link name="base_link">
    <visual>
        <origin xyz="0 0 0" rpy="0 0 0"/>
        <geometry>
            <mesh filename="package://arm_description/meshes/base.stl"
                  scale="1.0 1.0 1.0"/>
        </geometry>
        <material name="gray">
            <color rgba="0.5 0.5 0.5 1"/>
        </material>
    </visual>
    <collision>
        <origin xyz="0 0 0" rpy="0 0 0"/>
        <geometry>
            <mesh filename="package://arm_description/meshes/base_collision.stl"
                  scale="1.0 1.0 1.0"/>
        </geometry>
    </collision>
</link>
```

### 25.6.2 3D模型文件格式

| 格式 | 优点 | 缺点 |
|------|------|------|
| STL（.stl） | 广泛支持、二进制格式小 | 只有几何、无颜色 |
| Collada（.dae） | 支持颜色纹理材质 | 文件较大 |
| OBJ（.obj） | 通用格式 | 需配套MTL文件 |

### 25.6.3 创建简化碰撞模型

为提升碰撞检测性能，通常为复杂的可视化模型创建简化的碰撞模型：

```cpp
#include <iostream>
#include <limits>
#include <open3d/Open3D.h>

int main(int argc, char **argv) {
  if (argc != 3) {
    std::cerr << "Usage: simplify_mesh INPUT.stl OUTPUT.stl\n";
    return 2;
  }
  open3d::geometry::TriangleMesh mesh;
  if (!open3d::io::ReadTriangleMesh(argv[1], mesh) || mesh.triangles_.empty()) {
    std::cerr << "Cannot read a nonempty triangle mesh\n";
    return 1;
  }
  mesh.RemoveDuplicatedVertices();
  mesh.RemoveDuplicatedTriangles();
  mesh.RemoveDegenerateTriangles();
  mesh.RemoveUnreferencedVertices();
  auto simplified = mesh.SimplifyQuadricDecimation(500, std::numeric_limits<double>::infinity(), 1.0);
  if (simplified->triangles_.empty() || simplified->triangles_.size() > 500) {
    std::cerr << "Quadric decimation could not reach the 500-face target for this mesh\n";
    return 1;
  }
  simplified->ComputeTriangleNormals();
  if (!open3d::io::WriteTriangleMesh(argv[2], *simplified)) return 1;
  std::cout << "原始面数: " << mesh.triangles_.size()
            << "\n简化后面数: " << simplified->triangles_.size() << '\n';
  return 0;
}
```

Open3D 的 C++ 接口使用二次误差度量简化网格，目标面数为 500。先按 25.2 节底座的半径 `0.08 m`、高度 `0.09 m` 生成圆柱网格，再简化并取回显示。

```bash
# COM260 终端
source ~/.config/ros2-course-com260-ch24-ch25/env.bash
ros2 run mesh_tools_cpp make_base_mesh ~/ros2_course_com260_ch24_ch25_ws/base.stl
ros2 run mesh_tools_cpp simplify_mesh ~/ros2_course_com260_ch24_ch25_ws/base.stl ~/ros2_course_com260_ch24_ch25_ws/base_collision.stl
```

```bash
# x86 宿主机终端：取回两个网格；COM260 的 SSH 别名为 com260
scp com260:ros2_course_com260_ch24_ch25_ws/base.stl ~/ros2_course_com260_ch24_ch25_humble_ws/ch25_student_ws/src/arm_description/meshes/base.stl
scp com260:ros2_course_com260_ch24_ch25_ws/base_collision.stl ~/ros2_course_com260_ch24_ch25_humble_ws/ch25_student_ws/src/arm_description/meshes/base_collision.stl
bash course_support/k3_com260_kit/scripts/x86-ch24-ch25.bash exec ch25 bash

# 容器终端：重新安装模型资源
cd /workspace/ch25_student_ws
colcon build --packages-select arm_description --symlink-install
source install/setup.bash
```

将 25.6.1 的 `link` 放入完整的 `<robot name="mesh_arm">...</robot>`，保存为 `urdf/mesh_arm.urdf`。在 `robot` 内加入固定父坐标系，使单个底座也有可查询的 TF：

```xml
<link name="world"/>
<joint name="world_base" type="fixed">
  <parent link="world"/><child link="base_link"/>
</joint>
```

停止原模型显示后运行：

```bash
ros2 launch arm_description display.launch.py \
  model:=/workspace/ch25_student_ws/src/arm_description/urdf/mesh_arm.urdf gui:=false
```

把 Orbit 视角调近底座（Distance 约 0.4，Focal Point 的 Z 约 0.045），在 RViz 的 RobotModel 中分别查看 Visual 和 Collision：前者使用原网格，后者使用简化后的网格。按 Ctrl+C 退出。

![500 面碰撞网格](../lab_manuals_k3_com260_kit/images/ch25/mesh-500.png)

### 25.6.4 检查网格文件路径

```bash
# x86 容器终端
source /workspace/ch25_student_ws/install/setup.bash
ros2 pkg prefix arm_description
find -L /workspace/ch25_student_ws/install/arm_description -type f \( -name "*.stl" -o -name "*.dae" \)
```

## 25.7 模型验证与调试

### 25.7.1 使用check_urdf工具

```bash
# x86 容器终端；工具已包含在课程镜像中
cd /workspace/ch25_student_ws/src/arm_description/urdf
check_urdf six_dof_arm.urdf
# 应输出 Successfully Parsed XML 和从 base_link 开始的关节树
```

### 25.7.2 生成模型关系图

```bash
# x86 容器终端
cd /workspace/ch25_student_ws/src/arm_description/urdf
urdf_to_graphiz six_dof_arm.urdf
# 输出文件：six_dof_arm.pdf
```

### 25.7.3 Rviz调试技巧

在Rviz中添加以下显示组件进行调试：RobotModel 显示机器人模型，TF 显示坐标系，MotionPlanning 用于 MoveIt2 规划显示。

### 25.7.4 官方要点——模型验证工具链与官方调试手法

官方教程推荐三层验证：语法层用 `check_urdf <file>` 或 `xmllint --noout` 做 XML 校验（本章仿真实例的 `xmllint` 命令即源自此）；结构层用 `urdf_to_graphiz` 生成连杆关节拓扑图，一眼看出父链错误（如末连杆悬空、关节共轴冲突）；运行时层用 `joint_state_publisher_gui` 拖动滑块观察 RViz 中连杆联动是否符合预期（对应练习第 4 题）。官方还提示：3D 网格（练习第 5 题）的碰撞模型讲究"简化"，文档建议把 STL/DAE 用 MeshLab 等工具抽壳减面，碰撞网格顶点数控制在数百量级，否则 MoveIt 的碰撞检测在每 tick 都会成为性能瓶颈。

## 课后练习

1. 编写一个六自由度机械臂的URDF文件，包含底座、三个连杆、腕部和末端执行器，使用不同的颜色区分各部件。

2. 使用Xacro重构上述URDF，定义连杆长度、颜色等参数为变量，并使用宏简化代码。

3. 创建一个SRDF文件，定义arm_group和gripper两个规划组，并添加home和vertical两个预设位姿。

4. 编写launch文件，在Rviz中可视化机械臂模型，并使用joint_state_publisher_gui手动控制各关节运动。

5. 导入一个3D模型（STL或DAE）作为机械臂连杆的可视化模型，并创建简化的碰撞检测模型。

---

## 仿真结合实例（当前仓库）：xArm Xacro、SRDF 与 RViz RobotModel

### 目标与知识点对应

把本章的 URDF/Xacro、SRDF 规划组和 RViz RobotModel 放入 xArm6 仿真，观察机器人描述如何同时被 `robot_state_publisher`、MoveIt2 和 Gazebo 使用。

### 运行步骤

使用公共环境中已安装的 `xarm_description` 2.0.0：

```bash
# x86 宿主机终端：先结束学生工作容器
cd ~/ROS2_RISCV_COM260_CH24_CH25
bash course_support/k3_com260_kit/scripts/x86-ch24-ch25.bash stop ch25
bash course_support/k3_com260_kit/scripts/x86-ch24-ch25.bash start-joints ch25-xarm
bash course_support/k3_com260_kit/scripts/x86-ch24-ch25.bash exec ch25-xarm bash

# 容器终端：展开模型并检查
xacro "$(ros2 pkg prefix xarm_ros2_arm_only)/share/xarm_ros2_arm_only/urdf/arm_only_xarm.urdf.xacro" use_ros2_control:=false > /workspace/xarm.urdf
check_urdf /workspace/xarm.urdf
```

```bash
# COM260 终端：发布关节状态
source ~/.config/ros2-course-com260-ch24-ch25/env.bash
ros2 run arm_joint_pub_lab arm_joints_pub1
```

按 Ctrl+C 停止 COM260 发布器，在 x86 宿主机运行 `bash course_support/k3_com260_kit/scripts/x86-ch24-ch25.bash stop ch25-xarm` 关闭显示。

### 观察结果

RViz 中应显示 xArm 连杆、关节和 `xarm` 规划组；改变 Xacro 参数后重新展开，可比较底座高度等几何参数的影响。

### 源码与边界

相关文件包括：Xacro 模型位于 `src_k3_com260_kit/xarm_ros2_arm_only/urdf/arm_only_xarm.urdf.xacro`，SRDF 位于 `src_k3_com260_kit/xarm_ros2_arm_only/config/xarm.srdf`，RViz 配置位于 `src_k3_com260_kit/xarm_ros2_arm_only/config/arm_only_moveit.rviz`。底层描述包与网格位于 `src/xarm_description/`，启动时由包路径加载。

![xArm 连杆及关节运动](../lab_manuals_k3_com260_kit/images/ch24/arm_joints_pub1.gif)

[连续 RViz 录像](../lab_manuals_k3_com260_kit/images/ch24/arm_joints_pub1.mp4) · [第25章运行证据](../lab_manuals_k3_com260_kit/runtime_evidence.md#ch25)。

学习材料：
- ROS 2 官方文档 —— URDF 与 Xacro 教程：https://docs.ros.org/en/jazzy/Tutorials.html
- MoveIt 官方文档 —— Setup Assistant：https://moveit.picknik.ai/
- ros2_control 官方文档 —— 控制器与硬件接口：https://control.ros.org/
- xacro 官方仓库与文档：https://github.com/ros/xacro
- The Construct —— 机械臂建模课程：https://www.theconstructsim.com/
- Robotics Back-End —— URDF 建模实战教程：https://roboticsbackend.com/
