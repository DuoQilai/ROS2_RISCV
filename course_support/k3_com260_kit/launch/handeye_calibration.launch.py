"""Calibrate the fixed camera against the xArm wrist marker."""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    path = get_package_share_directory('easy_handeye2') + '/launch/calibrate.launch.py'
    return LaunchDescription([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path),
        launch_arguments={
            'name': 'xarm', 'calibration_type': 'eye_on_base',
            'robot_base_frame': 'base_link', 'robot_effector_frame': 'gripper_centor_link',
            'tracking_base_frame': 'camera_link', 'tracking_marker_frame': 'aruco_1'
        }.items())])
