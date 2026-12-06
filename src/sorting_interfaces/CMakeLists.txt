cmake_minimum_required(VERSION 3.8)
project(sorting_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Block.msg"
  "msg/BlockArray.msg"
  "msg/Task.msg"
  "msg/TaskStatus.msg"
  "srv/DetectBlocks.srv"
  "srv/SpawnBlocks.srv"
  "srv/ResetScene.srv"
  "srv/StartSorting.srv"
  "srv/GetStatus.srv"
  "action/Gripper.action"
  DEPENDENCIES std_msgs geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
