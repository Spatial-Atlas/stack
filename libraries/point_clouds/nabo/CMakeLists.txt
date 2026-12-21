cmake_minimum_required(VERSION 3.16.3)
project(nabo VERSION 1.0.0 LANGUAGES CXX)

# Define compiler options
if (NOT CMAKE_BUILD_TYPE STREQUAL "Debug")
  add_definitions(-O3)
endif(NOT CMAKE_BUILD_TYPE STREQUAL "Debug")

# Find dependencies
find_package(Eigen3 REQUIRED)

########################
## Library definition ##
########################
add_library(knn STATIC
  src/${PROJECT_NAME}/nabo.cpp
  src/${PROJECT_NAME}/kdtree_cpu.cpp
)
target_include_directories(knn PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(knn PRIVATE
  Eigen3::Eigen
)
set_target_properties(knn PROPERTIES POSITION_INDEPENDENT_CODE ON)
set_target_properties(knn PROPERTIES OUTPUT_NAME "${PROJECT_NAME}_knn")
add_library(${PROJECT_NAME}::knn ALIAS knn)

#############
## Install ##
#############
install(
  TARGETS
    knn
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
