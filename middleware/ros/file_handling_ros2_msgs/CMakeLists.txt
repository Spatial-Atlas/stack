cmake_minimum_required(VERSION 3.16.3)
project(file_handling_ros2_msgs)

# ROS 2 runtime loads message type support via shared libraries (dlopen).
set(BUILD_SHARED_LIBS ON)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/FileErrorDescriptor.msg"
  "srv/LoadFile.srv"
  "srv/SaveFile.srv"
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
