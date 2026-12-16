cmake_minimum_required(VERSION 3.16)
project(handeye_motion_cpp)

find_package(ament_cmake REQUIRED)
find_package(moveit_fk_ik_lab_cpp REQUIRED)

set(nodes sample_poses)
foreach(node IN LISTS nodes)
  add_executable(${node} src/${node}.cpp)
  target_compile_features(${node} PRIVATE cxx_std_17)
  ament_target_dependencies(${node} moveit_fk_ik_lab_cpp)
endforeach()

install(TARGETS ${nodes} DESTINATION lib/${PROJECT_NAME})
ament_package()
