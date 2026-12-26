cmake_minimum_required(VERSION 3.16.3)
project(slam_map_benchmarks VERSION 1.0.0 LANGUAGES CXX)

find_package(benchmark REQUIRED)
find_package(slam REQUIRED)

add_executable(map_data_structure_benchmarks
  src/map_data_structure_benchmarks.cpp
)
target_compile_features(map_data_structure_benchmarks PRIVATE cxx_std_17)
target_link_libraries(map_data_structure_benchmarks PRIVATE
  benchmark::benchmark
  slam::data_structures
  slam::octree
  slam::voxel_hashing
)

include(GNUInstallDirs)
install(
  TARGETS map_data_structure_benchmarks
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)
