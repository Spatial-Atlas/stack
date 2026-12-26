cmake_minimum_required(VERSION 3.16.3)
project(geodetic_ros2_msgs)

# ROS 2 runtime loads message type support via shared libraries (dlopen).
# Force shared only for this package, even if the workspace default is static.
set(BUILD_SHARED_LIBS ON)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/GnssLlaPosition.msg"
  "msg/GeodeticFrameMetadata.msg"
  "msg/UtmPosition.msg"
  "msg/UtmPoseStamped.msg"
  DEPENDENCIES
    builtin_interfaces
    geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
