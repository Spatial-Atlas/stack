cmake_minimum_required(VERSION 3.16.3)
project(visualization_utils_ros2 VERSION 0.1.0 LANGUAGES CXX)

# Enable handling the Qt5 moc processor automatically.
# This is necessary for any class that uses the Q_OBJECT macro.
set(CMAKE_AUTOMOC ON)

# Find colcon and ROS2 dependencies
find_package(ament_cmake REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(rviz_rendering REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)

########################
## Library definition ##
########################
add_library(${PROJECT_NAME} SHARED
  src/PointCloudDisplay.cpp
  # We need to include the header files in the library target so that
  # pluginlib can register the class as a plugin
  include/visualization_utils_ros2/PointCloudDisplay.hpp
)

set(COLCON_PACKAGE_DEPENDENCIES
  pluginlib
  rclcpp
  rviz_common
  rviz_rendering
  sensor_msgs
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(${PROJECT_NAME}
  Qt5::Widgets
  pluginlib::pluginlib
  rclcpp::rclcpp
  rviz_common::rviz_common
  rviz_rendering::rviz_rendering
  ${sensor_msgs_TARGETS}
)

# Export the plugin description file for rviz to find the plugin
pluginlib_export_plugin_description_file(rviz_common plugin_description.xml)

#############
## Install ##
#############
install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib/${PROJECT_NAME}
  LIBRARY DESTINATION lib/${PROJECT_NAME}
  RUNTIME DESTINATION bin/${PROJECT_NAME}
)
install(DIRECTORY include/
  DESTINATION include
)
install(FILES plugin_description.xml
  DESTINATION share/${PROJECT_NAME}
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${COLCON_PACKAGE_DEPENDENCIES})

ament_package()
