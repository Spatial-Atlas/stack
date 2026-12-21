cmake_minimum_required(VERSION 3.16.3)
project(file_handling VERSION 1.0.0 LANGUAGES CXX)

find_package(logging REQUIRED COMPONENTS core)

# Library
add_library(core STATIC
  src/${PROJECT_NAME}/FileErrorDescriptor.cpp
  src/${PROJECT_NAME}/file_path_validation.cpp
)
target_include_directories(core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(core PUBLIC
  logging::core
)
set_target_properties(core PROPERTIES OUTPUT_NAME "${PROJECT_NAME}_core")
add_library(${PROJECT_NAME}::core ALIAS core)

# Install targets
include(GNUInstallDirs)
install(
  TARGETS
    core
  EXPORT ${PROJECT_NAME}_Targets
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)
install(DIRECTORY include/
  DESTINATION include
)
install(FILES ${CMAKE_BINARY_DIR}/compile_commands.json
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)
install(
  EXPORT ${PROJECT_NAME}_Targets
  FILE ${PROJECT_NAME}Targets.cmake
  NAMESPACE ${PROJECT_NAME}::
  DESTINATION share/${PROJECT_NAME}
)
include(CMakePackageConfigHelpers)
configure_package_config_file(
  ${CMAKE_CURRENT_SOURCE_DIR}/cmake/${PROJECT_NAME}Config.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}Config.cmake
  INSTALL_DESTINATION share/${PROJECT_NAME}
)
write_basic_package_version_file(
  "${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}ConfigVersion.cmake"
  VERSION ${PROJECT_VERSION}
  COMPATIBILITY SameMajorVersion
)
install(
  FILES
    ${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}Config.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}ConfigVersion.cmake
  DESTINATION share/${PROJECT_NAME}
)
