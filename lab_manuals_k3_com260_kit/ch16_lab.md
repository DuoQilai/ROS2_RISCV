# 第16章 实验指导书：机械臂 URDF 建模与状态发布

## 仿真验证：自定义 URDF 与课程 TurtleBot3 Burger TF 对照

### 实验目标

先用本实验的三自由度 Xacro 在 RViz 中验证 link/joint 和关节状态，再用 `robot_sim_demo` 对照真实 Gazebo 机器人状态发布和传感器 TF。

### 运行步骤

先完成[第25章公共环境](ch00_common_setup.md#ch25)。先观察自定义模型，再关闭它并启动 Burger；两者不要同时发布同名 TF。

```bash
# x86 终端 1：显示参考模型
cd ~/ROS2_RISCV_COM260_CH24_CH25
bash course_support/k3_com260_kit/scripts/x86-ch24-ch25.bash start-model ch16-ref \
  arm_description display_three_dof.launch.py gui:=false
```

```bash
# COM260 终端 2
source ~/.config/ros2-course-com260-ch24-ch25/env.bash
ros2 run arm_state_publisher state_publisher
```

```bash
# COM260 发布器先按 Ctrl+C 停止；在 x86 终端 1 切换场景
bash course_support/k3_com260_kit/scripts/x86-ch24-ch25.bash stop ch16-ref
bash course_support/k3_com260_kit/scripts/x86-ch24-ch25.bash start-burger ch16-burger
bash course_support/k3_com260_kit/scripts/x86-ch24-ch25.bash exec ch16-burger \
  ros2 run tf2_ros tf2_echo base_link laser_link
# 按 Ctrl+C 结束查询后关闭仿真
bash course_support/k3_com260_kit/scripts/x86-ch24-ch25.bash stop ch16-burger
```

### 观察与验收

自定义模型的关节角变化应反映到 RViz RobotModel；TurtleBot3 Burger 侧可看到独立的传感器 TF。源码：`src_k3_com260_kit/arm_description/`、`src_k3_com260_kit/arm_state_publisher/`、`src_k3_pico_itx/robot_sim_demo/models/turtlebot3_burger/model.sdf`。两套模型不能混用 frame 或关节名。

## 实际运行证据

![三自由度模型](images/ch25/state_publisher.png)

![关节与夹爪联动](images/ch25/state_publisher.gif)

[连续 RViz 录像](images/ch25/state_publisher.mp4) · [Burger TF 对照](images/ch25/burger-tf.png)。模型展开、关节与 TF 数据见[第25章运行证据](runtime_evidence.md#ch25)。

> **对应理论章节**：第25章《ROS2机械臂建模（URDF/Xacro）》
> **实验课时**：2课时  
> **实验代码**：`src_k3_com260_kit/arm_description/`、`src_k3_com260_kit/arm_state_publisher/`（三自由度臂 URDF/Xacro 与 C++ 状态发布器）  

## 实验目标
- 掌握URDF语法和link/joint配置方法
- 学会创建3自由度机械臂的URDF模型
- 掌握Xacro的宏定义和数学计算功能
- 能够在RViz2中可视化自定义机械臂模型
- 学会用关节状态发布器驱动自建模型运动

## 实验环境
- ROS 2 Humble
- URDF/Xacro工具链
- RViz2可视化工具
- joint_state_publisher_gui

## 参考代码说明
`src_k3_com260_kit/arm_description/`、`src_k3_com260_kit/arm_state_publisher/` 是 ament_cmake 功能包；按公共环境构建后可运行参考模型，也可按下面步骤在自己的学生包中逐步建立模型：

```text
src_k3_com260_kit/
├── arm_description/urdf/three_dof_arm.urdf
├── arm_description/urdf/three_dof_arm.xacro
├── arm_description/launch/display_three_dof.launch.py
├── arm_state_publisher/src/state_publisher.cpp
└── my_arm_description/                  # 本实验逐步建立的模型
```

- `three_dof_arm.xacro` 定义了底座 + 3个旋转关节（`joint1` 绕Z轴，`joint2`/`joint3` 绕Y轴）与两个夹爪指关节（`finger1_joint`/`finger2_joint`），使用 `xacro:property` 常量（M_PI、阻尼、摩擦）与惯性矩阵宏（`cylinder_inertial`、`box_inertial`），与本实验16.5节练习的写法一致。
- `state_publisher.cpp` 以正弦/往复规律发布 `joint1`~`joint3` 与 `finger1_joint`、`finger2_joint` 的关节角（夹爪周期性开合），配合 `robot_state_publisher` 可在 RViz2 中观察模型运动，关节命名与 `three_dof_arm` 模型一致。

参考运行方式：
```bash
# x86 终端：启动参考模型及 RViz
bash course_support/k3_com260_kit/scripts/x86-ch24-ch25.bash start-model ch16-ref \
  arm_description display_three_dof.launch.py gui:=false
# COM260 终端：运行发布器
source ~/.config/ros2-course-com260-ch24-ch25/env.bash
ros2 run arm_state_publisher state_publisher
```

## 实验步骤

### 16.1 创建功能包
```bash
# x86 宿主机终端：先停止上一显示，再进入学生工作容器
cd ~/ROS2_RISCV_COM260_CH24_CH25
bash course_support/k3_com260_kit/scripts/x86-ch24-ch25.bash start-workspace ch16
bash course_support/k3_com260_kit/scripts/x86-ch24-ch25.bash exec ch16 bash

# 容器终端
mkdir -p /workspace/ch16_student_ws/src
cd /workspace/ch16_student_ws/src
ros2 pkg create my_arm_description --build-type ament_cmake
cd my_arm_description
mkdir -p urdf launch rviz config
```

在 `CMakeLists.txt` 中安装资源：

```cmake
cmake_minimum_required(VERSION 3.8)
project(my_arm_description)
find_package(ament_cmake REQUIRED)
install(DIRECTORY urdf launch rviz config DESTINATION share/${PROJECT_NAME})
ament_package()
```

### 16.2 创建3自由度机械臂URDF
创建 `urdf/simple_arm.urdf`（可对照参考实现 `src_k3_com260_kit/arm_description/urdf/three_dof_arm.urdf`）:
```xml
<?xml version="1.0"?>
<robot name="simple_arm">
    <!-- 底座 -->
    <link name="base_link">
        <visual>
            <origin rpy="0 0 0" xyz="0 0 0.05"/>
            <geometry><cylinder length="0.1" radius="0.08"/></geometry>
            <material name="gray">
                <color rgba="0.5 0.5 0.5 1"/>
            </material>
        </visual>
        <collision>
            <origin rpy="0 0 0" xyz="0 0 0.05"/>
            <geometry><cylinder length="0.1" radius="0.08"/></geometry>
        </collision>
        <inertial>
            <mass value="0.5"/>
            <inertia ixx="0.001" ixy="0" ixz="0" iyy="0.001" iyz="0" izz="0.001"/>
        </inertial>
    </link>

    <!-- 关节1: 绕Z轴旋转 (腰部) -->
    <joint name="joint1" type="revolute">
        <parent link="base_link"/>
        <child link="link1"/>
        <origin rpy="0 0 0" xyz="0 0 0.1"/>
        <axis xyz="0 0 1"/>
        <limit effort="100" velocity="1.0" lower="-3.14" upper="3.14"/>
    </joint>

    <!-- 连杆1 -->
    <link name="link1">
        <visual>
            <geometry><box size="0.08 0.06 0.25"/></geometry>
            <origin rpy="0 0 0" xyz="0 0 0.125"/>
            <material name="blue">
                <color rgba="0 0 1 1"/>
            </material>
        </visual>
        <collision>
            <geometry><box size="0.08 0.06 0.25"/></geometry>
            <origin rpy="0 0 0" xyz="0 0 0.125"/>
        </collision>
        <inertial>
            <mass value="0.3"/>
            <inertia ixx="0.001" ixy="0" ixz="0" iyy="0.001" iyz="0" izz="0.001"/>
        </inertial>
    </link>

    <!-- 关节2: 绕Y轴旋转 (肩部) -->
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
            <geometry><cylinder length="0.3" radius="0.025"/></geometry>
            <origin rpy="0 0 0" xyz="0 0 0.15"/>
            <material name="red">
                <color rgba="1 0 0 1"/>
            </material>
        </visual>
        <collision>
            <geometry><cylinder length="0.3" radius="0.025"/></geometry>
            <origin rpy="0 0 0" xyz="0 0 0.15"/>
        </collision>
        <inertial>
            <mass value="0.2"/>
            <inertia ixx="0.001" ixy="0" ixz="0" iyy="0.001" iyz="0" izz="0.001"/>
        </inertial>
    </link>

    <!-- 关节3: 绕Y轴旋转 (肘部) -->
    <joint name="joint3" type="revolute">
        <parent link="link2"/>
        <child link="link3"/>
        <origin rpy="0 0 0" xyz="0 0 0.3"/>
        <axis xyz="0 1 0"/>
        <limit effort="100" velocity="1.0" lower="-2.09" upper="2.09"/>
    </joint>

    <!-- 连杆3 (末端) -->
    <link name="link3">
        <visual>
            <geometry><box size="0.03 0.03 0.15"/></geometry>
            <origin rpy="0 0 0" xyz="0 0 0.075"/>
            <material name="green">
                <color rgba="0 1 0 1"/>
            </material>
        </visual>
        <collision>
            <geometry><box size="0.03 0.03 0.15"/></geometry>
            <origin rpy="0 0 0" xyz="0 0 0.075"/>
        </collision>
        <inertial>
            <mass value="0.1"/>
            <inertia ixx="0.001" ixy="0" ixz="0" iyy="0.001" iyz="0" izz="0.001"/>
        </inertial>
    </link>
</robot>
```

### 16.3 检查URDF语法
```bash
# x86 容器终端，当前目录为学生包
check_urdf urdf/simple_arm.urdf
urdf_to_graphiz urdf/simple_arm.urdf
# 输出 simple_arm.pdf
```

### 16.4 创建launch文件显示模型
创建 `launch/display_urdf.launch.py`:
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
    share = get_package_share_directory("my_arm_description")
    model = LaunchConfiguration("model")
    description = ParameterValue(Command(["xacro ", model], on_stderr="warn"), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument("model", default_value=os.path.join(share, "urdf", "simple_arm.urdf")),
        DeclareLaunchArgument("gui", default_value="true"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": description}], output="screen"),
        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui",
             condition=IfCondition(LaunchConfiguration("gui"))),
        Node(package="rviz2", executable="rviz2",
             arguments=["-d", os.path.join(share, "rviz", "display.rviz")], output="screen"),
    ])
```

保存 `rviz/display.rviz`：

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

在RViz2中查看模型:
```bash
# x86 容器终端
cd /workspace/ch16_student_ws
colcon build --packages-select my_arm_description --symlink-install
source install/setup.bash
ros2 launch my_arm_description display_urdf.launch.py
```

在RViz2中:
- 设置Fixed Frame为base_link
- 添加RobotModel显示插件
- 添加TF显示插件
- 拖动joint1/joint2/joint3滑块观察运动

完成上述观察后按 Ctrl+C，结束显示再编辑下一模型。

![学生自建 URDF](images/ch25/simple-arm.png)

[自建模型滑块运动录像](images/ch25/simple-arm.mp4)。

### 16.5 创建Xacro版本模型
创建 `urdf/materials.xacro`:
```xml
<?xml version="1.0"?>
<robot name="materials" xmlns:xacro="http://www.ros.org/wiki/xacro">
    <material name="gray"><color rgba="0.5 0.5 0.5 1"/></material>
    <material name="blue"><color rgba="0 0 1 1"/></material>
    <material name="red"><color rgba="1 0 0 1"/></material>
    <material name="green"><color rgba="0 1 0 1"/></material>
    <material name="orange"><color rgba="1 0.5 0 1"/></material>
</robot>
```

创建 `urdf/macros.xacro`:
```xml
<?xml version="1.0"?>
<robot name="macros" xmlns:xacro="http://www.ros.org/wiki/xacro">
    <xacro:macro name="inertia_box" params="m w h d">
        <inertial>
            <mass value="${m}"/>
            <inertia ixx="${m*(h*h + d*d)/12}" ixy="0" ixz="0"
                     iyy="${m*(w*w + d*d)/12}" iyz="0"
                     izz="${m*(w*w + h*h)/12}"/>
        </inertial>
    </xacro:macro>

    <xacro:macro name="inertia_cylinder" params="m r l">
        <inertial>
            <mass value="${m}"/>
            <inertia ixx="${m*(3*r*r + l*l)/12}" ixy="0" ixz="0"
                     iyy="${m*(3*r*r + l*l)/12}" iyz="0"
                     izz="${m*r*r/2}"/>
        </inertial>
    </xacro:macro>
</robot>
```

创建 `urdf/simple_arm.xacro`（可对照参考实现 `src_k3_com260_kit/arm_description/urdf/three_dof_arm.xacro`，后者在相同结构上增加了夹爪指关节）:
```xml
<?xml version="1.0"?>
<robot name="simple_arm" xmlns:xacro="http://www.ros.org/wiki/xacro">
    <xacro:property name="PI" value="3.1415926"/>
    <xacro:property name="damping" value="50.0"/>
    <xacro:property name="friction" value="1.0"/>

    <xacro:include filename="$(find my_arm_description)/urdf/materials.xacro"/>
    <xacro:include filename="$(find my_arm_description)/urdf/macros.xacro"/>

    <link name="base_link">
        <visual>
            <origin rpy="0 0 0" xyz="0 0 0.05"/>
            <geometry><cylinder length="0.1" radius="0.08"/></geometry>
            <material name="gray"/>
        </visual>
        <collision>
            <origin rpy="0 0 0" xyz="0 0 0.05"/>
            <geometry><cylinder length="0.1" radius="0.08"/></geometry>
        </collision>
        <inertia_cylinder m="0.5" r="0.08" l="0.1"/>
    </link>

    <joint name="joint1" type="revolute">
        <parent link="base_link"/><child link="link1"/>
        <origin rpy="0 0 0" xyz="0 0 0.1"/>
        <axis xyz="0 0 1"/>
        <limit effort="100" velocity="1.0" lower="${-PI}" upper="${PI}"/>
        <dynamics damping="${damping}" friction="${friction}"/>
    </joint>

    <link name="link1">
        <visual>
            <geometry><box size="0.08 0.06 0.25"/></geometry>
            <origin rpy="0 0 0" xyz="0 0 0.125"/>
            <material name="blue"/>
        </visual>
        <collision>
            <geometry><box size="0.08 0.06 0.25"/></geometry>
            <origin rpy="0 0 0" xyz="0 0 0.125"/>
        </collision>
        <inertia_box m="0.3" w="0.08" h="0.06" d="0.25"/>
    </link>

    <joint name="joint2" type="revolute">
        <parent link="link1"/><child link="link2"/>
        <origin rpy="0 0 0" xyz="0 0 0.25"/>
        <axis xyz="0 1 0"/>
        <limit effort="100" velocity="1.0" lower="${-PI*2/3}" upper="${PI*2/3}"/>
        <dynamics damping="${damping}" friction="${friction}"/>
    </joint>

    <link name="link2">
        <visual>
            <geometry><cylinder length="0.3" radius="0.025"/></geometry>
            <origin rpy="0 0 0" xyz="0 0 0.15"/>
            <material name="red"/>
        </visual>
        <collision>
            <geometry><cylinder length="0.3" radius="0.025"/></geometry>
            <origin rpy="0 0 0" xyz="0 0 0.15"/>
        </collision>
        <inertia_cylinder m="0.2" r="0.025" l="0.3"/>
    </link>

    <joint name="joint3" type="revolute">
        <parent link="link2"/><child link="link3"/>
        <origin rpy="0 0 0" xyz="0 0 0.3"/>
        <axis xyz="0 1 0"/>
        <limit effort="100" velocity="1.0" lower="${-PI*2/3}" upper="${PI*2/3}"/>
        <dynamics damping="${damping}" friction="${friction}"/>
    </joint>

    <link name="link3">
        <visual>
            <geometry><box size="0.03 0.03 0.15"/></geometry>
            <origin rpy="0 0 0" xyz="0 0 0.075"/>
            <material name="green"/>
        </visual>
        <collision>
            <geometry><box size="0.03 0.03 0.15"/></geometry>
            <origin rpy="0 0 0" xyz="0 0 0.075"/>
        </collision>
        <inertia_box m="0.1" w="0.03" h="0.03" d="0.15"/>
    </link>
</robot>
```

### 16.6 测试Xacro转换
```bash
# x86 容器终端
cd /workspace/ch16_student_ws
source install/setup.bash
xacro src/my_arm_description/urdf/simple_arm.xacro > /workspace/test_arm.urdf
check_urdf /workspace/test_arm.urdf
# 成功时输出 Successfully Parsed XML；下列 diff 会显示树结构与空文本的差异
# 该比较的状态 1 表示输出不同，不表示模型解析失败
diff <(check_urdf /workspace/test_arm.urdf 2>&1) <(echo "")
```

### 16.7 添加夹爪
扩展模型，在link3末端添加夹爪。创建 `urdf/simple_arm_gripper.xacro`:
```xml
<?xml version="1.0"?>
<robot name="simple_arm_gripper" xmlns:xacro="http://www.ros.org/wiki/xacro">
    <xacro:include filename="$(find my_arm_description)/urdf/simple_arm.xacro"/>

    <joint name="gripper_joint" type="fixed">
        <parent link="link3"/><child link="gripper_base"/>
        <origin rpy="0 0 0" xyz="0 0 0.15"/>
    </joint>

    <link name="gripper_base">
        <visual>
            <geometry><box size="0.06 0.04 0.02"/></geometry>
            <material name="orange"/>
        </visual>
    </link>

    <joint name="finger1_joint" type="prismatic">
        <parent link="gripper_base"/><child link="finger1"/>
        <origin rpy="0 0 0" xyz="0 -0.02 0"/>
        <axis xyz="0 1 0"/>
        <limit effort="10" velocity="0.5" lower="0" upper="0.03"/>
    </joint>

    <link name="finger1">
        <visual>
            <geometry><box size="0.02 0.04 0.05"/></geometry>
            <origin rpy="0 0 0" xyz="0 0.04 0.025"/>
            <material name="gray"/>
        </visual>
    </link>

    <joint name="finger2_joint" type="prismatic">
        <parent link="gripper_base"/><child link="finger2"/>
        <origin rpy="0 0 0" xyz="0 0.02 0"/>
        <axis xyz="0 -1 0"/>
        <limit effort="10" velocity="0.5" lower="0" upper="0.03"/>
    </joint>

    <link name="finger2">
        <visual>
            <geometry><box size="0.02 0.04 0.05"/></geometry>
            <origin rpy="0 0 0" xyz="0 0.04 0.025"/>
            <material name="gray"/>
        </visual>
    </link>
</robot>
```

创建 `launch/display_xacro.launch.py`:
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
    share = get_package_share_directory("my_arm_description")
    model = LaunchConfiguration("model")
    description = ParameterValue(Command(["xacro ", model], on_stderr="warn"), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument("model", default_value=os.path.join(share, "urdf", "simple_arm_gripper.xacro")),
        DeclareLaunchArgument("gui", default_value="true"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": description}], output="screen"),
        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui",
             condition=IfCondition(LaunchConfiguration("gui"))),
        Node(package="rviz2", executable="rviz2",
             arguments=["-d", os.path.join(share, "rviz", "display.rviz")], output="screen"),
    ])
```

编译并查看完整模型:
```bash
# x86 容器终端：先用 GUI 滑块观察夹爪
cd /workspace/ch16_student_ws
colcon build --packages-select my_arm_description --symlink-install
source install/setup.bash
ros2 launch my_arm_description display_xacro.launch.py
# 按 Ctrl+C 停止 GUI，再用 C++ 发布器驱动
ros2 launch my_arm_description display_xacro.launch.py gui:=false
```

在RViz2中拖动所有滑块，包括finger1_joint和finger2_joint，观察夹爪开合。

也可以运行参考代码的状态发布器，观察关节状态如何驱动该模型：
```bash
# COM260 新终端
source ~/.config/ros2-course-com260-ch24-ch25/env.bash
ros2 run arm_state_publisher state_publisher
# 按 Ctrl+C 停止发布器
```

这里的两指轴向相反、行程均为 `0～0.03 m`，GUI 可分别在限位内调整。参考 C++ 发布器针对 `three_dof_arm` 的同向轴使用一正一负的位移；用于本节模型时，两指会同向移动，负位移还会越过本节模型的下限。`robot_state_publisher` 只转换输入状态，不替代限位控制。观察这两种结果时，应同时比较轴向、关节值和 TF。

![学生模型夹爪滑块](images/ch25/gripper-sliders.png)

![五个滑块的调整过程](images/ch25/gripper-sliders.gif)

[滑块操作与保存配置录像](images/ch25/gripper-sliders.mp4) · [C++ 驱动学生模型截图](images/ch25/student-cpp.png) · [C++ 驱动连续录像](images/ch25/student-cpp.mp4)。

### 16.8 保存RViz2配置
在RViz2中完成显示配置后:
- 调整好视角 (按Ctrl+0重置视角)
- 按Ctrl+S保存配置到 `my_arm_description/rviz/display.rviz`
- 下次启动时可以在launch文件中指定该配置

### 16.9 模型参数修改练习
修改以下参数，观察效果变化:
```bash
# 修改连杆长度
# 在simple_arm.xacro中找到link1的box size，将z方向的0.25改为0.35

# 修改关节限位
# 将joint2的lower从约-2.09改为-1.57，upper从约2.09改为1.57
# Xacro 中对应 ${-PI*2/3} / ${PI*2/3}，只修改 joint2 的 limit

# 添加新的连杆
# 在link3后添加joint4和link4，增加一个自由度
```

可在 `simple_arm.xacro` 的 `</robot>` 前添加以下连杆与关节：

```xml
<link name="link4">
  <visual>
    <origin xyz="0 0 0.05"/>
    <geometry><box size="0.03 0.03 0.1"/></geometry>
    <material name="orange"/>
  </visual>
</link>
<joint name="joint4" type="revolute">
  <parent link="link3"/><child link="link4"/>
  <origin xyz="0 0 0.15"/>
  <axis xyz="0 0 1"/>
  <limit effort="10" velocity="1.0" lower="-1.57" upper="1.57"/>
</joint>
```

重新展开并查看修改后的模型：

```bash
# x86 容器终端，先按 Ctrl+C 关闭当前显示
source /workspace/ch16_student_ws/install/setup.bash
xacro /workspace/ch16_student_ws/src/my_arm_description/urdf/simple_arm.xacro > /workspace/modified_arm.urdf
check_urdf /workspace/modified_arm.urdf
ros2 launch my_arm_description display_xacro.launch.py model:=/workspace/modified_arm.urdf
```

观察加长的 link1、joint2 滑块的限位及新增的 joint4/link4，完成后按 Ctrl+C。

![加长 link1 并添加 joint4 的模型](images/ch25/modified-arm.png)

[修改后模型的滑块运动录像](images/ch25/modified-arm.mp4)。

## 实验结果与分析
- 通过URDF成功创建了3自由度机械臂模型，在RViz2中完整显示
- Xacro通过宏定义和数学表达式简化了模型描述，减少了重复代码
- check_urdf工具确保模型语法正确，urdf_to_graphiz生成了直观的模型结构图
- 夹爪使用prismatic关节实现了平移开合运动
- 参考代码 `arm_state_publisher/src/state_publisher.cpp` 驱动 `three_dof_arm` 模型实现了关节正弦运动与夹爪周期开合，验证了"模型+状态发布器"组合的正确性

先在 COM260 按 Ctrl+C 停止发布器，再在 x86 容器内按 Ctrl+C 结束 launch。退出容器终端后，在 x86 宿主机运行 `bash course_support/k3_com260_kit/scripts/x86-ch24-ch25.bash stop ch16`。

## 思考题
1. URDF中revolute和prismatic关节有什么区别? 各适合什么应用场景?
2. Xacro的宏定义有哪些优势? 在复杂机器人建模中如何组织模块化Xacro文件?
3. inertial参数对仿真有什么影响? 如果全部设为0会怎样?
4. 如何为机械臂添加更多的自由度? 需要注意哪些约束?
