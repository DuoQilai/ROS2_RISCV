"""Load the xArm model for one native C++ MoveIt example."""
from pathlib import Path

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    arm = Path(get_package_share_directory("xarm_ros2_arm_only"))
    config = Path(get_package_share_directory("xarm_moveit_config")) / "config"
    description = xacro.process_file(
        str(arm / "urdf/arm_only_xarm.urdf.xacro"),
        mappings={"use_ros2_control": "false"}).toxml()
    parameters = {
        "robot_description": description,
        "robot_description_semantic": (config / "xarm.srdf").read_text(),
        "robot_description_kinematics": {
            "xarm": {"kinematics_solver": "kdl_kinematics_plugin/KDLKinematicsPlugin",
                     "kinematics_solver_timeout": 0.2}},
        "robot_description_planning": yaml.safe_load(
            (arm / "config/arm_only_joint_limits.yaml").read_text()),
        "use_sim_time": LaunchConfiguration("use_sim_time"),
    }
    return LaunchDescription([
        DeclareLaunchArgument("package", default_value="moveit_fk_ik_lab_cpp"),
        DeclareLaunchArgument("executable", default_value="fk_demo"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        Node(package=LaunchConfiguration("package"),
             executable=LaunchConfiguration("executable"),
             parameters=[parameters], output="screen", sigterm_timeout="15"),
    ])
