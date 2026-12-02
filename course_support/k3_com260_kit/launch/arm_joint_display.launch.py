"""Display externally published xArm joint states with MoveIt and RViz."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from xacro import process_file


def generate_launch_description():
    share = get_package_share_directory("xarm_ros2_arm_only")
    description = process_file(os.path.join(share, "urdf", "arm_only_xarm.urdf.xacro"),
                               mappings={"use_ros2_control": "false"}).toxml()
    return LaunchDescription([
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": description}], output="screen"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, "launch", "arm_only_move_group.launch.py")),
            launch_arguments={"use_sim_time": "false", "use_rviz": "true"}.items()),
    ])
