cmake_minimum_required(VERSION 3.16.3)
project(pointmatcher_ros2 VERSION 1.0.0 LANGUAGES CXX)

# Find colcon and ROS2 dependencies
set(COLCON_PACKAGE_DEPENDENCIES
  rclcpp
  sensor_msgs
)
find_package(ament_cmake REQUIRED)
foreach(PKG ${COLCON_PACKAGE_DEPENDENCIES})
  find_package(${PKG} REQUIRED)
endforeach()

# Find other dependencies
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED COMPONENTS chrono date_time filesystem program_options system thread timer)
find_package(nabo REQUIRED COMPONENTS knn)
find_package(pointmatcher REQUIRED COMPONENTS core)

########################
## Library definition ##
########################
add_library(core STATIC
  src/serialization.cpp
  src/RosPointCloud2Deserializer.cpp
)
target_include_directories(core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(core PUBLIC
  Eigen3::Eigen
  Boost::chrono
  Boost::date_time
  Boost::filesystem
  Boost::program_options
  Boost::system
  Boost::thread
  Boost::timer
  nabo::knn
  pointmatcher::core
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
)
set_target_properties(core PROPERTIES OUTPUT_NAME "${PROJECT_NAME}_core")
add_library(${PROJECT_NAME}::core ALIAS core)

#############
## Install ##
#############
install(
  TARGETS
    core
  EXPORT ${PROJECT_NAME}_Targets
  ARCHIVE DESTINATION lib/${PROJECT_NAME}
  LIBRARY DESTINATION lib/${PROJECT_NAME}
  RUNTIME DESTINATION bin/${PROJECT_NAME}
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
ament_export_targets(${PROJECT_NAME}_Targets HAS_LIBRARY_TARGET)
ament_export_dependencies(${COLCON_PACKAGE_DEPENDENCIES})

#############
## Testing ##
#############
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  
  ament_add_gtest(test_core
    test/RosPointCloud2DeserializerTest.cpp
  )
  add_dependencies(test_core
    core
  )
  target_include_directories(test_core PUBLIC
    include
  )
  target_link_libraries(test_core
    gtest_main
    Eigen3::Eigen
    pointmatcher::core
    rclcpp::rclcpp
    ${sensor_msgs_TARGETS}
    core
  )

  install(
    TARGETS
      test_core
    RUNTIME DESTINATION bin
  )
endif()

ament_package()