cmake_minimum_required(VERSION 3.16.3)
project(slam_ros2_msgs)

# ROS 2 runtime loads message type support via shared libraries (dlopen).
# Force shared only for this package, even if the workspace default is static.
set(BUILD_SHARED_LIBS ON)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geodetic_ros2_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ExecutionStage.msg"
  "msg/ExecutionStageStamped.msg"
  "msg/FusionAnchoringMode.msg"
  "msg/FusionAnchoringModeStamped.msg"
  "msg/FusionMaster.msg"
  "msg/FusionMasterStamped.msg"
  "msg/FusionQuality.msg"
  "msg/FusionQualityStamped.msg"
  "msg/FusionStage.msg"
  "msg/FusionStageStamped.msg"
  "msg/GenericOperationMode.msg"
  "msg/GenericOperationModeStamped.msg"
  "msg/GeodeticAnchor.msg"
  "msg/GeodeticAnchorStamped.msg"
  "msg/InitialGuessMethod.msg"
  "msg/LocalizationQuality.msg"
  "msg/LocalizationQualityStamped.msg"
  "msg/MapAnchorType.msg"
  "msg/MapAnchorTypeStamped.msg"
  "msg/MapIoStatus.msg"
  "msg/MapIoStatusStamped.msg"
  "msg/OperationMode.msg"
  "msg/OperationModeStamped.msg"
  "srv/GetGeodeticAnchor.srv"
  "srv/SetGeodeticAnchor.srv"
  "srv/SwitchGenericOperationMode.srv"
  "srv/SwitchFusionAnchoringMode.srv"
  "srv/SwitchOperationMode.srv"
  "srv/WorkflowBuildMap.srv"
  "srv/WorkflowRelocalize.srv"
  DEPENDENCIES
    builtin_interfaces
    geodetic_ros2_msgs
    geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
