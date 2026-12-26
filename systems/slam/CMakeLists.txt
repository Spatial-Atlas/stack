cmake_minimum_required(VERSION 3.16.3)
project(slam VERSION 1.0.0 LANGUAGES CXX)

# Enable interprocedural optimization (LTO)
include(CheckIPOSupported)
check_ipo_supported(RESULT supported OUTPUT error)
set(CMAKE_INTERPROCEDURAL_OPTIMIZATION TRUE)

# Find depends
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED)
find_package(kinematics_cpp REQUIRED COMPONENTS core)
find_package(pointmatcher REQUIRED COMPONENTS core)
find_package(logging REQUIRED COMPONENTS core)
find_package(file_handling REQUIRED COMPONENTS core)
find_package(file_handling_flatbuffers REQUIRED)
find_package(sensors REQUIRED COMPONENTS core)
find_package(GTSAM REQUIRED)
find_package(TBB REQUIRED)
find_package(GeographicLib REQUIRED)
find_package(PDAL REQUIRED CONFIG)
find_package(tl-expected CONFIG REQUIRED)
find_package(OpenMP REQUIRED)

# Library
## Data Structures
add_library(data_structures STATIC
  # Enumerations
  src/${PROJECT_NAME}/enumerations/ExecutionStage.cpp
  src/${PROJECT_NAME}/enumerations/FusionAnchoringMode.cpp
  src/${PROJECT_NAME}/enumerations/FusionMaster.cpp
  src/${PROJECT_NAME}/enumerations/FusionQuality.cpp
  src/${PROJECT_NAME}/enumerations/FusionStage.cpp
  src/${PROJECT_NAME}/enumerations/GenericOperationMode.cpp
  src/${PROJECT_NAME}/enumerations/InitialGuessMethod.cpp
  src/${PROJECT_NAME}/enumerations/OperationMode.cpp
  # Structs
  src/${PROJECT_NAME}/data_structures/AxisAlignedBoundingBox.cpp
  src/${PROJECT_NAME}/data_structures/KnnResult.cpp
  src/${PROJECT_NAME}/data_structures/Vector.cpp
  src/${PROJECT_NAME}/data_structures/Voxel.cpp
  # TODO move to separate libraries/packages
  src/${PROJECT_NAME}/kinematics/CoordinateFramesManager.cpp
  src/${PROJECT_NAME}/gnss/gnss_utilities.cpp
  src/${PROJECT_NAME}/gnss/DualGnssAligner.cpp
  src/${PROJECT_NAME}/sensors/SensorConfig.cpp
)
target_include_directories(data_structures PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(data_structures PUBLIC 
  Eigen3::Eigen
  GeographicLib::GeographicLib
  gtsam
  OpenMP::OpenMP_CXX
  TBB::tbb
  logging::core
  sensors::core
  kinematics_cpp::core
  pointmatcher::core
)
set_target_properties(data_structures PROPERTIES OUTPUT_NAME "${PROJECT_NAME}_data_structures")
add_library(${PROJECT_NAME}::data_structures ALIAS data_structures)

## Octree
add_library(octree STATIC
  src/${PROJECT_NAME}/data_structures/octree/Knn.cpp
  src/${PROJECT_NAME}/data_structures/octree/Octree.cpp
  src/${PROJECT_NAME}/data_structures/octree/SurfaceNormalEstimator.cpp
)
target_include_directories(octree PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(octree PUBLIC
  Eigen3::Eigen
  OpenMP::OpenMP_CXX
  kinematics_cpp::core
  pointmatcher::core
  logging::core
  data_structures
)
set_target_properties(octree PROPERTIES OUTPUT_NAME "${PROJECT_NAME}_octree")
add_library(${PROJECT_NAME}::octree ALIAS octree)

## Voxel Hashing
add_library(voxel_hashing STATIC
  src/${PROJECT_NAME}/data_structures/voxel_hashing/GridIndex.cpp
  src/${PROJECT_NAME}/data_structures/voxel_hashing/Knn.cpp
  src/${PROJECT_NAME}/data_structures/voxel_hashing/SurfaceNormalEstimator.cpp
  src/${PROJECT_NAME}/data_structures/voxel_hashing/VoxelBlock.cpp
  src/${PROJECT_NAME}/data_structures/voxel_hashing/VoxelHashMapCpu.cpp
)
target_include_directories(voxel_hashing PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_features(voxel_hashing PUBLIC cxx_std_17)
target_link_libraries(voxel_hashing PUBLIC
  octree
)
set_target_properties(voxel_hashing PROPERTIES OUTPUT_NAME "${PROJECT_NAME}_voxel_hashing")
add_library(${PROJECT_NAME}::voxel_hashing ALIAS voxel_hashing)

## Data Structures
add_library(map STATIC
  src/${PROJECT_NAME}/enumerations/MapAnchorType.cpp
  src/${PROJECT_NAME}/enumerations/MapIoStatus.cpp
  src/${PROJECT_NAME}/data_structures/Map.cpp
)
target_include_directories(map PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(map PUBLIC 
  Eigen3::Eigen
  OpenMP::OpenMP_CXX
  TBB::tbb
  logging::core
  kinematics_cpp::core
  pointmatcher::core
  octree
  voxel_hashing
)
set_target_properties(map PROPERTIES OUTPUT_NAME "${PROJECT_NAME}_map")
add_library(${PROJECT_NAME}::map ALIAS map)

## File Handling
add_library(file_handling STATIC
  src/${PROJECT_NAME}/file_handling/GeodeticMapConverter.cpp
  src/${PROJECT_NAME}/file_handling/MapFileManager.cpp
  src/${PROJECT_NAME}/file_handling/ply.cpp
  src/${PROJECT_NAME}/file_handling/serialization_map.cpp
)
target_include_directories(file_handling PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_include_directories(file_handling SYSTEM PRIVATE
  ${PDAL_INCLUDE_DIRS}
)
target_link_libraries(file_handling PUBLIC
  file_handling::core
  pdalcpp
  tl::expected
  map
)
set_target_properties(file_handling PROPERTIES OUTPUT_NAME "${PROJECT_NAME}_file_handling")
add_library(${PROJECT_NAME}::file_handling ALIAS file_handling)

## Algorithms
add_library(algorithms STATIC
  src/${PROJECT_NAME}/algorithms/ImuForwardIntegrator.cpp
  src/${PROJECT_NAME}/algorithms/PointCloudDeskewer.cpp
  src/${PROJECT_NAME}/algorithms/PointToPlaneIcp.cpp
  src/${PROJECT_NAME}/algorithms/TrajectoryEstimatorFactorGraphs.cpp
)
add_dependencies(algorithms
  data_structures  
  octree
  voxel_hashing
)
target_include_directories(algorithms PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(algorithms PUBLIC
  Eigen3::Eigen
  Boost::headers
  OpenMP::OpenMP_CXX
  pointmatcher::core
  logging::core
  data_structures
  octree
  voxel_hashing
)
set_target_properties(algorithms PROPERTIES OUTPUT_NAME "${PROJECT_NAME}_algorithms")
add_library(${PROJECT_NAME}::algorithms ALIAS algorithms)

## Behavior
add_library(behavior STATIC
  src/${PROJECT_NAME}/behavior/initial_guess_search.cpp
  src/${PROJECT_NAME}/behavior/bootstrapping_state.cpp
  src/${PROJECT_NAME}/behavior/LocalizationValidator.cpp
  src/${PROJECT_NAME}/behavior/PointCloudInertialLocalizer.cpp
)
add_dependencies(behavior
  data_structures
  octree
  voxel_hashing
  map
  algorithms
)
target_include_directories(behavior PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(behavior PUBLIC
  Eigen3::Eigen
  logging::core
  data_structures
  octree
  algorithms
)
set_target_properties(behavior PROPERTIES OUTPUT_NAME "${PROJECT_NAME}_behavior")
add_library(${PROJECT_NAME}::behavior ALIAS behavior)

## System
add_library(systems STATIC
  src/${PROJECT_NAME}/Relocalizer.cpp
  src/${PROJECT_NAME}/TrajectoryFusion.cpp
  src/${PROJECT_NAME}/SlamManager.cpp
)
add_dependencies(systems
  data_structures
  octree
  voxel_hashing
  map
  algorithms
  behavior
)
target_include_directories(systems PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(systems PUBLIC
  Eigen3::Eigen
  logging::core
  file_handling_flatbuffers::time
  file_handling_flatbuffers::geodetics
  file_handling_flatbuffers::kinematics
  file_handling_flatbuffers::point_clouds
  file_handling_flatbuffers::temp_map
  data_structures
  file_handling
  octree
  voxel_hashing
  map
  algorithms
  behavior
)
set_target_properties(systems PROPERTIES OUTPUT_NAME "${PROJECT_NAME}_systems")
add_library(${PROJECT_NAME}::systems ALIAS systems)

# Install targets
include(GNUInstallDirs)
install(
  TARGETS
    data_structures
    octree
    voxel_hashing
    map
    file_handling
    algorithms
    behavior
    systems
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
  add_executable(data_structures_unit_tests
    tests/data_structures/test_Map.cpp
  )
  target_link_libraries(data_structures_unit_tests PRIVATE
    gtest
    gtest_main
    pthread
    data_structures
    map
    octree
    voxel_hashing
  )

  add_executable(sensors_unit_tests
    tests/sensors/test_SensorConfig.cpp
  )
  target_link_libraries(sensors_unit_tests PRIVATE
    gtest
    gtest_main
    pthread
    data_structures
  )

  add_executable(octree_unit_tests
    tests/data_structures/octree/test_AxisAlignedBoundingBox.cpp
    tests/data_structures/octree/test_Knn.cpp
    tests/data_structures/octree/test_Octree.cpp
    tests/data_structures/octree/test_Vector.cpp
  )
  target_link_libraries(octree_unit_tests PRIVATE
    gtest
    gtest_main
    pthread
    data_structures
    octree
    file_handling
  )

  add_executable(voxel_hashing_unit_tests
    tests/data_structures/voxel_hashing/test_VoxelBlock.cpp
    tests/data_structures/voxel_hashing/test_VoxelHashMapCpu.cpp
  )
  target_link_libraries(voxel_hashing_unit_tests PRIVATE
    gtest
    gtest_main
    pthread
    data_structures
    voxel_hashing
  )

  add_executable(file_handling_unit_tests
    tests/file_handling/test_ply.cpp
  )
  target_link_libraries(file_handling_unit_tests PRIVATE
    gtest
    gtest_main
    pthread
    octree
    file_handling
  )

  add_executable(algorithms_unit_tests
    tests/algorithms/test_ImuForwardIntegrator.cpp
    tests/algorithms/test_PointCloudDeskewer.cpp
    tests/algorithms/test_PointToPlaneIcp.cpp
    tests/algorithms/test_TrajectoryEstimatorFactorGraphs.cpp
  )
  target_link_libraries(algorithms_unit_tests PRIVATE
    gtest
    gtest_main
    pthread
    algorithms
  )

  add_executable(behavior_unit_tests
    tests/behavior/test_initial_guess_search.cpp
    tests/behavior/test_bootstrapping_state.cpp
    tests/behavior/test_LocalizationValidator.cpp
    # tests/behavior/test_PointCloudInertialLocalizer.cpp
  )
  target_link_libraries(behavior_unit_tests PRIVATE
    gtest
    gtest_main
    pthread
    behavior
  )

  add_executable(kinematics_unit_tests
    tests/kinematics/test_CoordinateFramesManager.cpp
  )
  target_link_libraries(kinematics_unit_tests PRIVATE
    gtest
    gtest_main
    pthread
    systems
  )
  add_executable(gnss_unit_tests
    tests/gnss/test_TrajectoryFusion.cpp
    tests/gnss/test_DualGnssAligner.cpp
    tests/gnss/test_gnss_utilities.cpp
  )
  target_link_libraries(gnss_unit_tests PRIVATE
    gtest
    gtest_main
    pthread
    systems
  )

  install(
    TARGETS
      data_structures_unit_tests
      sensors_unit_tests
      octree_unit_tests
      voxel_hashing_unit_tests
      file_handling_unit_tests
      algorithms_unit_tests
      behavior_unit_tests
      kinematics_unit_tests
      gnss_unit_tests
    EXPORT ${PROJECT_NAME}_Targets
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}/${PROJECT_NAME}_tests
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}/${PROJECT_NAME}_tests
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}/${PROJECT_NAME}_tests
  )
  gtest_discover_tests(data_structures_unit_tests)
  gtest_discover_tests(sensors_unit_tests)
  gtest_discover_tests(octree_unit_tests)
  gtest_discover_tests(voxel_hashing_unit_tests)
  gtest_discover_tests(file_handling_unit_tests)
  gtest_discover_tests(algorithms_unit_tests)
  gtest_discover_tests(behavior_unit_tests)
  gtest_discover_tests(kinematics_unit_tests)
  gtest_discover_tests(gnss_unit_tests)
endif()
