cmake_minimum_required(VERSION 3.8)
project(moveit_planning_cpp)

find_package(ament_cmake REQUIRED)
find_package(moveit_fk_ik_lab_cpp REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(moveit_core REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)

foreach(program basic_planner goal_targets joint_sequence pose_sequence
                direct_ik direct_fk multi_target_planner)
  add_executable(${program} src/${program}.cpp)
  target_compile_features(${program} PRIVATE cxx_std_17)
  ament_target_dependencies(${program} moveit_fk_ik_lab_cpp
    moveit_ros_planning_interface moveit_ros_planning moveit_core rclcpp geometry_msgs)
  install(TARGETS ${program} DESTINATION lib/${PROJECT_NAME})
endforeach()

ament_package()
