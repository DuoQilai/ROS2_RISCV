cmake_minimum_required(VERSION 3.8)
project(moveit_cartesian_cpp)

find_package(ament_cmake REQUIRED)
find_package(moveit_fk_ik_lab_cpp REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)

foreach(program cartesian_line cartesian_arc curve_paths)
  add_executable(${program} src/${program}.cpp)
  target_include_directories(${program} PRIVATE include)
  target_compile_features(${program} PRIVATE cxx_std_17)
  ament_target_dependencies(${program} moveit_fk_ik_lab_cpp
    moveit_ros_planning_interface rclcpp geometry_msgs moveit_msgs)
  install(TARGETS ${program} DESTINATION lib/${PROJECT_NAME})
endforeach()

install(DIRECTORY include/ DESTINATION include)
ament_export_include_directories(include)
ament_export_dependencies(moveit_fk_ik_lab_cpp moveit_ros_planning_interface rclcpp geometry_msgs moveit_msgs)
ament_package()
