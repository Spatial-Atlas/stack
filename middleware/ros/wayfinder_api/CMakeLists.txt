cmake_minimum_required(VERSION 3.16.3)
project(wayfinder_api VERSION 0.1.0 LANGUAGES CXX)

# Find colcon and ROS2 dependencies
set(COLCON_PACKAGE_DEPENDENCIES
  file_handling_ros2_msgs
  geodetic_ros2_msgs
  geometry_msgs
  gps_msgs
  kinematics_ros2_msgs
  logging_ros2_msgs
  nav_msgs
  rclcpp
  rosbag2_cpp
  sensor_msgs
  slam_ros2
  slam_ros2_msgs
  std_srvs
  tf2_ros
  visualization_msgs
)
find_package(ament_cmake REQUIRED)
foreach(PKG ${COLCON_PACKAGE_DEPENDENCIES})
  find_package(${PKG} REQUIRED)
endforeach()

# Find other dependencies
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED COMPONENTS program_options)
find_package(kinematics_cpp REQUIRED COMPONENTS core)
find_package(logging REQUIRED COMPONENTS core)
find_package(pointmatcher_ros2 REQUIRED COMPONENTS core)
find_package(slam REQUIRED)

########################
## Library definition ##
########################
add_library(core STATIC
  src/wayfinder_api/MapClient.cpp
  src/wayfinder_api/WayfinderClient.cpp
  src/wayfinder_api/TrajectoryClient.cpp
  src/wayfinder_api/WorkflowClient.cpp
)
target_include_directories(core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_include_directories(core PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/../slam_ros2/include
)
target_link_libraries(core PUBLIC
  Eigen3::Eigen
  kinematics_cpp::core
  rclcpp::rclcpp
  slam_ros2::utilities
  ${file_handling_ros2_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${slam_ros2_msgs_TARGETS}
  ${std_srvs_TARGETS}
)
set_target_properties(core PROPERTIES OUTPUT_NAME "${PROJECT_NAME}_core")
add_library(${PROJECT_NAME}::core ALIAS core)

###########################
## Executable definition ##
###########################
add_executable(example_continuous_subscription
  src/example_continuous_subscription.cpp
)
target_include_directories(example_continuous_subscription PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(example_continuous_subscription PUBLIC
  core
)

add_executable(example_wait_for_one
  src/example_wait_for_one.cpp
)
target_include_directories(example_wait_for_one PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(example_wait_for_one PUBLIC
  core
)

add_executable(example_wait_for_geodesy_then_subscribe_T_utm_robot
  src/example_wait_for_geodesy_then_subscribe_T_utm_robot.cpp
)
target_include_directories(example_wait_for_geodesy_then_subscribe_T_utm_robot PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(example_wait_for_geodesy_then_subscribe_T_utm_robot PUBLIC
  core
)

add_executable(example_load_map_from_file
  src/example_load_map_from_file.cpp
)
target_include_directories(example_load_map_from_file PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(example_load_map_from_file PUBLIC
  core
)

add_executable(example_save_map_to_file
  src/example_save_map_to_file.cpp
)
target_include_directories(example_save_map_to_file PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(example_save_map_to_file PUBLIC
  core
)

add_executable(example_publish_map
  src/example_publish_map.cpp
)
target_include_directories(example_publish_map PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(example_publish_map PUBLIC
  core
)

add_executable(example_workflow_build_map
  src/example_workflow_build_map.cpp
)
target_include_directories(example_workflow_build_map PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(example_workflow_build_map PUBLIC
  core
)

add_executable(example_convert_map_file
  src/example_convert_map_file.cpp
)
target_include_directories(example_convert_map_file PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(example_convert_map_file PUBLIC
  slam::systems
  Boost::program_options
)

add_executable(example_workflow_relocalize_in_prior_map_with_gnss
  src/example_workflow_relocalize_in_prior_map_with_gnss.cpp
)
target_include_directories(example_workflow_relocalize_in_prior_map_with_gnss PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(example_workflow_relocalize_in_prior_map_with_gnss PUBLIC
  core
)

add_executable(example_workflow_relocalize_in_prior_map_with_manual_pose
  src/example_workflow_relocalize_in_prior_map_with_manual_pose.cpp
)
target_include_directories(example_workflow_relocalize_in_prior_map_with_manual_pose PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(example_workflow_relocalize_in_prior_map_with_manual_pose PUBLIC
  core
)

#############
## Install ##
#############
install(
  TARGETS
    core
    example_continuous_subscription
    example_wait_for_one
    example_wait_for_geodesy_then_subscribe_T_utm_robot
    example_load_map_from_file
    example_save_map_to_file
    example_publish_map
    example_workflow_build_map
    example_convert_map_file
    example_workflow_relocalize_in_prior_map_with_gnss
    example_workflow_relocalize_in_prior_map_with_manual_pose
  EXPORT ${PROJECT_NAME}_Targets
  ARCHIVE DESTINATION lib/${PROJECT_NAME}
  LIBRARY DESTINATION lib/${PROJECT_NAME}
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
  DESTINATION include
)
install(
  EXPORT ${PROJECT_NAME}_Targets
  FILE ${PROJECT_NAME}Config.cmake
  NAMESPACE ${PROJECT_NAME}::
  DESTINATION share/${PROJECT_NAME}
)
include(CMakePackageConfigHelpers)
write_basic_package_version_file(
  "${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}ConfigVersion.cmake"
  VERSION ${PROJECT_VERSION}
  COMPATIBILITY SameMajorVersion
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(trajectory_client_unit_test
    tests/test_trajectory_client.cpp
  )
  add_dependencies(trajectory_client_unit_test
    core
  )
  target_include_directories(trajectory_client_unit_test PUBLIC
    include
    ${CMAKE_CURRENT_SOURCE_DIR}/../slam_ros2/include
  )
  target_link_libraries(trajectory_client_unit_test
    gtest_main
    core
    rclcpp::rclcpp
    ${geodetic_ros2_msgs_TARGETS}
    ${geometry_msgs_TARGETS}
    ${kinematics_ros2_msgs_TARGETS}
  )

  ament_add_gtest(workflow_client_unit_test
    tests/test_workflow_client.cpp
  )
  add_dependencies(workflow_client_unit_test
    core
  )
  target_include_directories(workflow_client_unit_test PUBLIC
    include
    ${CMAKE_CURRENT_SOURCE_DIR}/../slam_ros2/include
  )
  target_link_libraries(workflow_client_unit_test
    gtest_main
    core
    rclcpp::rclcpp
    ${slam_ros2_msgs_TARGETS}
  )
endif()

ament_export_targets(${PROJECT_NAME}_Targets HAS_LIBRARY_TARGET)
ament_export_dependencies(${COLCON_PACKAGE_DEPENDENCIES} Eigen3 kinematics_cpp)

ament_package()
