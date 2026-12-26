cmake_minimum_required(VERSION 3.16.3)
project(file_handling_flatbuffers VERSION 1.0.0 LANGUAGES CXX)

find_package(FlatBuffers CONFIG REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(tl-expected CONFIG REQUIRED)
find_package(kinematics_cpp REQUIRED COMPONENTS core)
find_package(logging REQUIRED COMPONENTS core)
find_package(pointmatcher REQUIRED COMPONENTS core)
find_package(file_handling REQUIRED COMPONENTS core)
find_package(sensors REQUIRED COMPONENTS core)

# FlatBuffers code generation
include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/FlatBuffersCodegen.cmake)
set(FLATBUFFERS_GENERATED_ROOT_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated/")
generate_flatbuffer_sources(
  SCHEMA_DIR "${CMAKE_CURRENT_SOURCE_DIR}/flatbuffers"
  GENERATED_DIR "${FLATBUFFERS_GENERATED_ROOT_DIR}/${PROJECT_NAME}"
  SCHEMAS
    "${CMAKE_CURRENT_SOURCE_DIR}/flatbuffers/DataPoints.fbs"  
    "${CMAKE_CURRENT_SOURCE_DIR}/flatbuffers/Geodetics.fbs"  
    "${CMAKE_CURRENT_SOURCE_DIR}/flatbuffers/Kinematics.fbs"
    "${CMAKE_CURRENT_SOURCE_DIR}/flatbuffers/LinearAlgebra.fbs"
    "${CMAKE_CURRENT_SOURCE_DIR}/flatbuffers/TempMap.fbs"
    "${CMAKE_CURRENT_SOURCE_DIR}/flatbuffers/Time.fbs"
  TARGET_NAME ${PROJECT_NAME}_generated
  OUT_GENERATED_DIR FLATBUFFERS_GENERATED_DIR
  OUT_GENERATED_HEADERS FLATBUFFERS_GENERATED_HEADERS
)

# Library
add_library(time STATIC
  src/${PROJECT_NAME}/serialization_time.cpp
)
add_dependencies(time
  ${PROJECT_NAME}_generated
)
target_include_directories(time PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${FLATBUFFERS_GENERATED_ROOT_DIR}>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(time PUBLIC
  flatbuffers::flatbuffers
  file_handling::core
  logging::core
  tl::expected
)
set_target_properties(time PROPERTIES OUTPUT_NAME "${PROJECT_NAME}_time")
add_library(${PROJECT_NAME}::time ALIAS time)

add_library(linear_algebra STATIC
  src/${PROJECT_NAME}/serialization_linear_algebra.cpp
)
add_dependencies(linear_algebra
  ${PROJECT_NAME}_generated
)
target_include_directories(linear_algebra PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${FLATBUFFERS_GENERATED_ROOT_DIR}>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(linear_algebra PUBLIC
  Eigen3::Eigen
  flatbuffers::flatbuffers
  file_handling::core
  tl::expected
)
set_target_properties(linear_algebra PROPERTIES OUTPUT_NAME "${PROJECT_NAME}_linear_algebra")
add_library(${PROJECT_NAME}::linear_algebra ALIAS linear_algebra)

add_library(kinematics STATIC
  src/${PROJECT_NAME}/serialization_kinematics.cpp
)
add_dependencies(kinematics
  ${PROJECT_NAME}_generated
  linear_algebra
)
target_include_directories(kinematics PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${FLATBUFFERS_GENERATED_ROOT_DIR}>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(kinematics PUBLIC
  Eigen3::Eigen
  flatbuffers::flatbuffers
  tl::expected
  kinematics_cpp::core
  linear_algebra
)
set_target_properties(kinematics PROPERTIES OUTPUT_NAME "${PROJECT_NAME}_kinematics")
add_library(${PROJECT_NAME}::kinematics ALIAS kinematics)

add_library(geodetics STATIC
  src/${PROJECT_NAME}/serialization_geodetics.cpp
)
add_dependencies(geodetics
  ${PROJECT_NAME}_generated
  linear_algebra
)
target_include_directories(geodetics PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${FLATBUFFERS_GENERATED_ROOT_DIR}>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(geodetics PUBLIC
  Eigen3::Eigen
  flatbuffers::flatbuffers
  tl::expected
  linear_algebra
  sensors::core
)
set_target_properties(geodetics PROPERTIES OUTPUT_NAME "${PROJECT_NAME}_geodetics")
add_library(${PROJECT_NAME}::geodetics ALIAS geodetics)

add_library(point_clouds STATIC
  src/${PROJECT_NAME}/serialization_point_clouds.cpp
)
add_dependencies(point_clouds
  ${PROJECT_NAME}_generated
  linear_algebra
)
target_include_directories(point_clouds PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${FLATBUFFERS_GENERATED_ROOT_DIR}>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(point_clouds PUBLIC
  Eigen3::Eigen
  flatbuffers::flatbuffers
  tl::expected
  linear_algebra
  pointmatcher::core
)
set_target_properties(point_clouds PROPERTIES OUTPUT_NAME "${PROJECT_NAME}_point_clouds")
add_library(${PROJECT_NAME}::point_clouds ALIAS point_clouds)

add_library(temp_map STATIC
  src/${PROJECT_NAME}/file_io.cpp
)
add_dependencies(temp_map
  ${PROJECT_NAME}_generated
)
target_include_directories(temp_map PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${FLATBUFFERS_GENERATED_ROOT_DIR}>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(temp_map PUBLIC
  flatbuffers::flatbuffers
  tl::expected
  file_handling::core
)
set_target_properties(temp_map PROPERTIES OUTPUT_NAME "${PROJECT_NAME}_temp_map")
add_library(${PROJECT_NAME}::temp_map ALIAS temp_map)

# Install targets
include(GNUInstallDirs)
install(
  TARGETS
    linear_algebra
    kinematics
    geodetics
    point_clouds
    time
    temp_map
  EXPORT ${PROJECT_NAME}_Targets
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)
install(DIRECTORY include/
  DESTINATION include
)
install(
  FILES ${FLATBUFFERS_GENERATED_HEADERS}
  DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/file_handling_flatbuffers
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

# Testing workflow
include(CTest)
if(BUILD_TESTING)
  enable_testing()

  find_package(GTest REQUIRED)

  add_executable(file_handling_flatbuffers_unit_tests
    tests/test_serialization_data_points.cpp
    tests/test_serialization_geodetics.cpp
    tests/test_serialization_kinematics.cpp
    tests/test_serialization_linear_algebra.cpp
    tests/test_serialization_time.cpp
  )
  target_link_libraries(file_handling_flatbuffers_unit_tests PRIVATE
    gtest
    gtest_main
    pthread
    linear_algebra
    kinematics
    geodetics
    point_clouds
    time
    temp_map
  )
  install(
    TARGETS
      file_handling_flatbuffers_unit_tests
    EXPORT ${PROJECT_NAME}_Targets
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}/${PROJECT_NAME}_tests
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}/${PROJECT_NAME}_tests
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}/${PROJECT_NAME}_tests
  )
  gtest_discover_tests(file_handling_flatbuffers_unit_tests)
endif()
