cmake_minimum_required(VERSION 3.16.3)
project(test_ci_cpp VERSION 1.0.0 LANGUAGES CXX)

# Library
add_library(example_library
  src/ExampleClass.cpp
)
target_include_directories(example_library
  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
set_target_properties(example_library PROPERTIES OUTPUT_NAME "${PROJECT_NAME}_example_library")
add_library(${PROJECT_NAME}::example ALIAS example_library)

# Executable
add_executable(example_executable
  src/main.cpp
)
target_link_libraries(example_executable
  PRIVATE
  example_library
)

# Install targets
include(GNUInstallDirs)
install(
  TARGETS
    example_library
    example_executable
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

# Testing workflow
include(CTest)
if(BUILD_TESTING)
  enable_testing()

  find_package(GTest REQUIRED)

  # Tests
  add_executable(${PROJECT_NAME}_unit_tests
    tests/test_ExampleClass.cpp
  )
  target_link_libraries(${PROJECT_NAME}_unit_tests
    PRIVATE
    gtest gtest_main pthread
    example_library
  )
  install(
    TARGETS
      ${PROJECT_NAME}_unit_tests
    EXPORT ${PROJECT_NAME}_Targets
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
  )

  gtest_discover_tests(${PROJECT_NAME}_unit_tests)
endif()
