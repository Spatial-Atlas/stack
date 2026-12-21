cmake_minimum_required(VERSION 3.16.3)
project(logging VERSION 1.0.0 LANGUAGES CXX)

# Enable interprocedural optimization (LTO)
include(CheckIPOSupported)
check_ipo_supported(RESULT supported OUTPUT error)
set(CMAKE_INTERPROCEDURAL_OPTIMIZATION TRUE)

set(SPATIAL_ATLAS_LOG_WATERMARK
    "SpatialAtlas-Proprietary"
    CACHE STRING "Prefix watermark appended to log messages")

# Library
## Logging
find_package(fmt REQUIRED)

add_library(core STATIC
  src/${PROJECT_NAME}/EventSink.cpp
  src/${PROJECT_NAME}/StdoutEventSinkBackend.cpp
)
target_include_directories(core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_definitions(core PUBLIC
  SPATIAL_ATLAS_LOG_WATERMARK="${SPATIAL_ATLAS_LOG_WATERMARK}"
)
target_link_libraries(core PUBLIC
  fmt::fmt
)
set_target_properties(core PROPERTIES OUTPUT_NAME "${PROJECT_NAME}_logging")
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

# Testing workflow
include(CTest)
if(BUILD_TESTING)
  enable_testing()

  find_package(GTest REQUIRED)

  # Tests
  add_executable(event_sink_unit_tests
    tests/test_EventSink.cpp
  )
  target_link_libraries(event_sink_unit_tests PRIVATE
    gtest
    gtest_main
    pthread
    core
  )

  install(
    TARGETS
      event_sink_unit_tests
    EXPORT ${PROJECT_NAME}_Targets
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}/${PROJECT_NAME}_tests
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}/${PROJECT_NAME}_tests
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}/${PROJECT_NAME}_tests
  )
  gtest_discover_tests(event_sink_unit_tests)
endif()
