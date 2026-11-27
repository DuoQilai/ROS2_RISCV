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
