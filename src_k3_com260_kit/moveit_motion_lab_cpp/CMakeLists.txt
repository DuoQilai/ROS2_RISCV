cmake_minimum_required(VERSION 3.8)
project(moveit_motion_lab_cpp)

find_package(ament_cmake REQUIRED)
find_package(moveit_fk_ik_lab_cpp REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)

foreach(program joint_space_planner ik_planner velocity_controlled_planner
                gripper_controller complete_sequence state_monitor)
  add_executable(${program} src/${program}.cpp)
  target_compile_features(${program} PRIVATE cxx_std_17)
  ament_target_dependencies(${program}
    moveit_fk_ik_lab_cpp moveit_ros_planning_interface rclcpp geometry_msgs)
  install(TARGETS ${program} DESTINATION lib/${PROJECT_NAME})
endforeach()

ament_package()
