cmake_minimum_required(VERSION 3.16.3)
project(slam_ros2 VERSION 1.0.0 LANGUAGES CXX)

# Enable interprocedural optimization (LTO)
include(CheckIPOSupported)
check_ipo_supported(RESULT supported OUTPUT error)
set(CMAKE_INTERPROCEDURAL_OPTIMIZATION TRUE)

# Find colcon and ROS2 dependencies
set(COLCON_PACKAGE_DEPENDENCIES
  file_handling_ros2_msgs
  geodetic_ros2_msgs
  geometry_msgs
  gps_msgs
  kinematics_ros2_msgs
  nav_msgs
  message_filters
  logging_ros2_msgs
  pointmatcher_ros2
  rosgraph_msgs
  rosbag2_cpp
  rclcpp
  sensor_msgs
  slam_ros2_msgs
  std_msgs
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
find_package(yaml-cpp REQUIRED)
find_package(kinematics_cpp REQUIRED COMPONENTS core)
find_package(sensors REQUIRED COMPONENTS core)
find_package(logging REQUIRED COMPONENTS core)
find_package(slam REQUIRED)

########################
## Library definition ##
########################
add_library(utilities STATIC
  src/${PROJECT_NAME}/utilities/coordinate_frames_backend.cpp
  src/${PROJECT_NAME}/utilities/deserialization.cpp
  src/${PROJECT_NAME}/utilities/rosbag_utilities.cpp
  src/${PROJECT_NAME}/utilities/serialization.cpp
  src/${PROJECT_NAME}/utilities/SensorConfiguration.cpp
  src/${PROJECT_NAME}/utilities/slam_config_utils.cpp
  src/${PROJECT_NAME}/utilities/visualization_utils.cpp
  src/${PROJECT_NAME}/utilities/Tf2TransformProvider.cpp
  src/${PROJECT_NAME}/utilities/YamlTransformProvider.cpp
  src/${PROJECT_NAME}/utilities/Ros2EventSinkBackend.cpp
)
target_include_directories(utilities PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(utilities PUBLIC
  Eigen3::Eigen
  logging::core
  kinematics_cpp::core
  sensors::core
  pointmatcher_ros2::core
  slam::data_structures
  slam::voxel_hashing
  slam::map
  rclcpp::rclcpp
  rosbag2_cpp::rosbag2_cpp
  ${sensor_msgs_TARGETS}
  ${gps_msgs_TARGETS}
  ${logging_ros2_msgs_TARGETS}
  ${kinematics_ros2_msgs_TARGETS}
  ${geodetic_ros2_msgs_TARGETS}
  ${file_handling_ros2_msgs_TARGETS}
  ${slam_ros2_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${visualization_msgs_TARGETS}
  tf2_ros::tf2_ros
  yaml-cpp
)
set_target_properties(utilities PROPERTIES OUTPUT_NAME "${PROJECT_NAME}_utilities")
add_library(${PROJECT_NAME}::utilities ALIAS utilities)

add_library(slam STATIC
  src/${PROJECT_NAME}/relocalization_initial_guess_retrieval.cpp
  src/${PROJECT_NAME}/SlamNode.cpp
)
add_dependencies(slam
  utilities
)
target_include_directories(slam PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(slam PUBLIC
  slam::data_structures
  slam::voxel_hashing
  slam::map
  slam::algorithms
  slam::behavior
  slam::systems
  rclcpp::rclcpp
  tf2_ros::tf2_ros
  message_filters::message_filters
  ${file_handling_ros2_msgs_TARGETS}
  ${std_srvs_TARGETS}
  ${slam_ros2_msgs_TARGETS}
  utilities
)
set_target_properties(slam PROPERTIES OUTPUT_NAME "${PROJECT_NAME}_slam")
add_library(${PROJECT_NAME}::slam ALIAS slam)

add_library(trajectory_fuser STATIC
  src/${PROJECT_NAME}/TrajectoryFusionNode.cpp
)
add_dependencies(trajectory_fuser
  utilities
)
target_include_directories(trajectory_fuser PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(trajectory_fuser PUBLIC
  slam::data_structures
  slam::systems
  rclcpp::rclcpp
  tf2_ros::tf2_ros
  message_filters::message_filters
  ${std_srvs_TARGETS}
  utilities
)
set_target_properties(trajectory_fuser PROPERTIES OUTPUT_NAME "${PROJECT_NAME}_trajectory_fuser")
add_library(${PROJECT_NAME}::trajectory_fuser ALIAS trajectory_fuser)

add_library(orchestrator STATIC
  src/${PROJECT_NAME}/OrchestratorNode.cpp
)
add_dependencies(orchestrator
  utilities
)
target_include_directories(orchestrator PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(orchestrator PUBLIC
  slam::data_structures
  rclcpp::rclcpp
  ${std_srvs_TARGETS}
  utilities
)
set_target_properties(orchestrator PROPERTIES OUTPUT_NAME "${PROJECT_NAME}_orchestrator")
add_library(${PROJECT_NAME}::orchestrator ALIAS orchestrator)

add_library(sequential_replayer STATIC
  src/${PROJECT_NAME}/SequentialReplayer.cpp
)
add_dependencies(sequential_replayer
  utilities
  slam
  trajectory_fuser
)
if("$ENV{ROS_DISTRO}" STREQUAL "jazzy")
  target_compile_definitions(sequential_replayer PRIVATE
    ROS_DISTRO_JAZZY=1
  )
endif()
target_include_directories(sequential_replayer PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(sequential_replayer PUBLIC
  rosbag2_cpp::rosbag2_cpp
  ${rosgraph_msgs_TARGETS}
  rclcpp::rclcpp
  utilities
  slam
  trajectory_fuser
  orchestrator
)
set_target_properties(sequential_replayer PROPERTIES OUTPUT_NAME "${PROJECT_NAME}_sequential_replayer")
add_library(${PROJECT_NAME}::sequential_replayer ALIAS sequential_replayer)

add_library(transform_broadcaster STATIC
  src/${PROJECT_NAME}/TransformBroadcasterNode.cpp
)
add_dependencies(transform_broadcaster
  utilities
)
target_include_directories(transform_broadcaster PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(transform_broadcaster PUBLIC
  slam::data_structures
  Eigen3::Eigen
  logging::core
  rclcpp::rclcpp
  tf2_ros::tf2_ros
  utilities
)
set_target_properties(transform_broadcaster PROPERTIES OUTPUT_NAME "${PROJECT_NAME}_transform_broadcaster")
add_library(${PROJECT_NAME}::transform_broadcaster ALIAS transform_broadcaster)

add_library(dense_mapper STATIC
  src/${PROJECT_NAME}/DenseMappingNode.cpp
)
add_dependencies(dense_mapper
  utilities
)
target_include_directories(dense_mapper PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(dense_mapper PUBLIC
  slam::file_handling
  slam::voxel_hashing
  slam::map
  slam::systems
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  ${file_handling_ros2_msgs_TARGETS}
  tf2_ros::tf2_ros
  utilities
)
set_target_properties(dense_mapper PROPERTIES OUTPUT_NAME "${PROJECT_NAME}_dense_mapper")
add_library(${PROJECT_NAME}::dense_mapper ALIAS dense_mapper)

###########################
## Executable definition ##
###########################
add_executable(slam_node
  src/slam_node.cpp
)
add_dependencies(slam_node
  utilities
  slam
)
target_include_directories(slam_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(slam_node PRIVATE
  utilities
  slam
)

add_executable(trajectory_fusion_node
  src/trajectory_fusion_node.cpp
)
add_dependencies(trajectory_fusion_node
  utilities
  trajectory_fuser
)
target_include_directories(trajectory_fusion_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(trajectory_fusion_node PRIVATE
  utilities
  trajectory_fuser
)

add_executable(orchestrator_node
  src/orchestrator_node.cpp
)
add_dependencies(orchestrator_node
  utilities
  orchestrator
)
target_include_directories(orchestrator_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(orchestrator_node PUBLIC
  orchestrator
)

add_executable(sequential_replayer_node
  src/sequential_replayer_node.cpp
)
add_dependencies(sequential_replayer_node
  utilities
  sequential_replayer
)
target_include_directories(sequential_replayer_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(sequential_replayer_node PUBLIC
  sequential_replayer
)

add_executable(transform_broadcaster_node
  src/transform_broadcaster_node.cpp
)
add_dependencies(transform_broadcaster_node
  utilities
  transform_broadcaster
)
target_include_directories(transform_broadcaster_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(transform_broadcaster_node PRIVATE
  utilities
  transform_broadcaster
)

add_executable(dense_mapping_node
  src/dense_mapping_node.cpp
)
add_dependencies(dense_mapping_node
  utilities
  dense_mapper
)
target_include_directories(dense_mapping_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(dense_mapping_node PRIVATE
  utilities
  dense_mapper
)

#############
## Install ##
#############
install(
  TARGETS
    utilities
    slam
    slam_node
    trajectory_fuser
    trajectory_fusion_node
    orchestrator
    orchestrator_node
    sequential_replayer
    sequential_replayer_node
    transform_broadcaster
    transform_broadcaster_node
    dense_mapper
    dense_mapping_node
  EXPORT ${PROJECT_NAME}_Targets
  ARCHIVE DESTINATION lib/${PROJECT_NAME}
  LIBRARY DESTINATION lib/${PROJECT_NAME}
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
  DESTINATION include
)
install(
  DIRECTORY
    config
    launch
  DESTINATION share/${PROJECT_NAME}
)
install(
  PROGRAMS
    scripts/extract_static_transforms_from_mcap.py
    scripts/compute_T_base_gnss.py
    scripts/print_point_cloud_fields.py
    scripts/rerun_visualizer.py
  DESTINATION lib/${PROJECT_NAME}
)
install(
  FILES
    scripts/foxglove_pose_stamped_to_rpy.ts
    scripts/foxglove_latency_aggregate_to_plot.ts
  DESTINATION share/${PROJECT_NAME}/foxglove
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
  find_package(ament_cmake_pytest REQUIRED)

  ament_add_gtest(coordinate_frames_backend_unit_test
    tests/test_coordinate_frames_backend.cpp
  )
  add_dependencies(coordinate_frames_backend_unit_test
    utilities
  )
  target_include_directories(coordinate_frames_backend_unit_test PUBLIC
    include
  )
  target_link_libraries(coordinate_frames_backend_unit_test
    gtest_main
    rclcpp::rclcpp
    slam::systems
    utilities
  )

  ament_add_gtest(deserialization_unit_test
    tests/test_deserialization.cpp
  )
  add_dependencies(deserialization_unit_test
    utilities
  )
  target_include_directories(deserialization_unit_test PUBLIC
    include
  )
  target_link_libraries(deserialization_unit_test
    gtest_main
    utilities
  )

  ament_add_gtest(sensor_configuration_unit_test
    tests/test_sensor_configuration.cpp
  )
  add_dependencies(sensor_configuration_unit_test
    utilities
  )
  target_include_directories(sensor_configuration_unit_test PUBLIC
    include
  )
  target_link_libraries(sensor_configuration_unit_test
    gtest_main
    utilities
  )

  ament_add_gtest(slam_config_utils_unit_test
    tests/test_slam_config_utils.cpp
  )
  add_dependencies(slam_config_utils_unit_test
    utilities
  )
  target_include_directories(slam_config_utils_unit_test PUBLIC
    include
  )
  target_link_libraries(slam_config_utils_unit_test
    gtest_main
    utilities
  )

  ament_add_gtest(serialization_unit_test
    tests/test_serialization.cpp
  )
  add_dependencies(serialization_unit_test
    utilities
  )
  target_include_directories(serialization_unit_test PUBLIC
    include
  )
  target_link_libraries(serialization_unit_test
    gtest_main
    utilities
  )

  ament_add_gtest(gnss_utilities_unit_test
    tests/test_gnss_utilities.cpp
  )
  add_dependencies(gnss_utilities_unit_test
    utilities
  )
  target_include_directories(gnss_utilities_unit_test PUBLIC
    include
  )
  target_link_libraries(gnss_utilities_unit_test
    gtest_main
    utilities
  )

  ament_add_gtest(transform_broadcaster_node_unit_test
    tests/test_transform_broadcaster_node.cpp
  )
  add_dependencies(transform_broadcaster_node_unit_test
    utilities
    transform_broadcaster
  )
  target_include_directories(transform_broadcaster_node_unit_test PUBLIC
    include
  )
  target_link_libraries(transform_broadcaster_node_unit_test
    gtest_main
    transform_broadcaster
  )

  ament_add_gtest(dense_mapping_node_unit_test
    tests/test_dense_mapping_node.cpp
  )
  add_dependencies(dense_mapping_node_unit_test
    utilities
    dense_mapper
  )
  target_include_directories(dense_mapping_node_unit_test PUBLIC
    include
  )
  target_link_libraries(dense_mapping_node_unit_test
    gtest_main
    dense_mapper
  )

  ament_add_pytest_test(extract_static_transforms
    tests/test_extract_static_transforms_from_mcap.py
  )
endif()

ament_export_targets(${PROJECT_NAME}_Targets HAS_LIBRARY_TARGET)
ament_export_dependencies(${COLCON_PACKAGE_DEPENDENCIES})

ament_package()
