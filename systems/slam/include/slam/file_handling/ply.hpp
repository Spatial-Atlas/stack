#pragma once

#include <string>

#include <tl/expected.hpp>

#include <file_handling/FileErrorDescriptor.hpp>

#include "slam/data_structures/octree/Octree.hpp"
#include "slam/data_structures/typedefs.hpp"
#include "slam/data_structures/voxel_hashing/VoxelHashMapCpu.hpp"

namespace spatial_atlas::slam::file_handling {

/**
 * @brief Loads a PLY file into a new octree using PDAL.
 *
 * Internally loads points as DataPoints, computes bounds/centroid diagnostics,
 * warns when cloud bounds exceed the configured octree AABB, and inserts only
 * points that fit the target AABB.
 */
tl::expected<octree::Octree, ::file_handling::FileErrorDescriptor> loadOctreeFromPly(const std::string& filePath,
                                                                                     const octree::Octree::Parameters& octreeParameters);

tl::expected<voxel_hashing::VoxelHashMapCpu, ::file_handling::FileErrorDescriptor> loadVoxelHashMapFromPly(
    const std::string& filePath, const voxel_hashing::VoxelHashMapCpu::Parameters& voxelHashMapParameters);

/**
 * @brief Loads a PLY file into a PointMatcher point cloud using PDAL.
 *
 * Supports PLY ascii and binary_little_endian input formats. The returned
 * cloud includes XYZ features and a zero-initialized `normals` descriptor.
 */
template <typename PointType>
tl::expected<typename PointMatcher<PointType>::DataPoints, ::file_handling::FileErrorDescriptor> loadDataPointsFromPly(
    const std::string& filePath);

/**
 * @brief Saves all octree points to a PLY file.
 *
 * The file is written in ASCII PLY format and includes position and normal
 * fields (x, y, z, nx, ny, nz).
 */
tl::expected<void, ::file_handling::FileErrorDescriptor> saveOctreeToPly(const octree::Octree& octree, const std::string& filePath);

tl::expected<void, ::file_handling::FileErrorDescriptor> saveVoxelHashMapToPly(const voxel_hashing::VoxelHashMapCpu& voxelHashMap,
                                                                               const std::string& filePath);

}  // namespace spatial_atlas::slam::file_handling
