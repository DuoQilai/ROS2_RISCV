"""Run xArm planning with either mock controllers or Gazebo feedback."""
from pathlib import Path

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_nodes(context):
    arm = Path(get_package_share_directory("xarm_ros2_arm_only"))
    config = Path(get_package_share_directory("xarm_moveit_config")) / "config"
    gazebo = LaunchConfiguration("gazebo").perform(context).lower() == "true"
    description = xacro.process_file(
        str(arm / "urdf/arm_only_xarm.urdf.xacro"),
        mappings={"use_ros2_control": "true", "hardware_type": "mock_components"}).toxml()
    model_parameters = {
        "robot_description": description,
        "robot_description_semantic": (config / "xarm.srdf").read_text(),
        "robot_description_kinematics": yaml.safe_load(
            (arm / "config/arm_only_kinematics.yaml").read_text()),
        "robot_description_planning": yaml.safe_load(
            (arm / "config/arm_only_joint_limits.yaml").read_text()),
        "use_sim_time": gazebo,
    }
    parameters = {
        **model_parameters,
        "planning_pipelines": ["ompl"], "default_planning_pipeline": "ompl",
        "ompl": yaml.safe_load((config / "ompl_planning.yaml").read_text()),
        "publish_robot_description": False, "publish_robot_description_semantic": True,
        "publish_planning_scene": True, "publish_geometry_updates": True,
        "publish_state_updates": True, "publish_transforms_updates": True,
        "moveit_manage_controllers": False,
        **yaml.safe_load((arm / "config/moveit_controllers.yaml").read_text()),
    }
    nodes = [
        Node(package="moveit_ros_move_group", executable="move_group",
             parameters=[parameters], output="screen"),
        Node(package="rviz2", executable="rviz2",
             arguments=["-d", LaunchConfiguration("rviz_config")],
             parameters=[model_parameters], output="screen"),
    ]
    if gazebo:
        nodes.insert(0, IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(arm / "launch/arm_only.launch.py")),
            launch_arguments={"run_move_group": "false", "use_rviz": "false",
                              "position_proportional_gain": LaunchConfiguration("position_proportional_gain")}.items()))
    else:
        robot = {"robot_description": description, "use_sim_time": False}
        nodes.extend([
            Node(package="robot_state_publisher", executable="robot_state_publisher",
                 parameters=[robot], output="screen"),
            Node(package="controller_manager", executable="ros2_control_node",
                 parameters=[str(arm / "config/arm_only_controllers.yaml"), robot], output="screen"),
            TimerAction(period=2.0, actions=[Node(
                package="controller_manager", executable="spawner",
                arguments=["joint_state_broadcaster", "xarm_controller", "gripper_controller",
                           "--controller-manager-timeout", "60"], output="screen")]),
        ])
    return nodes


def generate_launch_description():
    config = Path(get_package_share_directory("xarm_moveit_config")) / "config"
    return LaunchDescription([
        DeclareLaunchArgument("gazebo", default_value="false"),
        DeclareLaunchArgument("position_proportional_gain", default_value="0.1"),
        DeclareLaunchArgument("rviz_config", default_value=str(config / "moveit.rviz")),
        OpaqueFunction(function=launch_nodes),
    ])
