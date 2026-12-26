#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

#include "slam/data_structures/AxisAlignedBoundingBox.hpp"
#include "slam/data_structures/Vector.hpp"
#include "slam/data_structures/Voxel.hpp"
#include "slam/data_structures/typedefs.hpp"

namespace spatial_atlas::slam::octree {

/**
 * @brief Octree data structure for spatial partitioning of points.
 *
 * The Octree class implements an octree for efficient spatial organization and querying of points in 3D space.
 * It supports configurable parameters such as root bounds, maximum depth, and maximum points per node.
 * Points can be inserted into the tree, which recursively subdivides space as needed.
 *
 * The attributes of this class are made public on purpose, to ensure that the class itself stays
 * simple and efficient, and to allow users to directly access the tree structure with custom operators.
 */
struct Octree {
  /**
   * @brief Parameters for configuring the octree.
   *
   * Contains settings for the root bounding box, maximum tree depth, and maximum points per node.
   */
  struct Parameters {
    Parameters() = default;
    Parameters(AxisAlignedBoundingBox rootBounds, float resolution = 0.1f);

    /**
     * @brief Computes the maximum depth based on bounds and resolution.
     *
     * This method calculates the maximum depth required to achieve the desired
     * resolution within the given bounds. The depth is determined by repeatedly
     * subdividing the bounding box until the smallest dimension of a voxel is
     * less than or equal to the resolution.
     *
     * @param bounds The root bounding box of the octree.
     * @param resolution The desired resolution of the octree, assumed to be >0.
     */
    static uint32_t computeMaxDepth(const AxisAlignedBoundingBox& bounds, const float resolution);

    AxisAlignedBoundingBox rootAabb_{200};
    uint32_t maxDepth_{10};
    FloatingPointType resolution_{0.1F};
  };

  /**
   * @brief Node structure representing an octree node.
   *
   * Each node contains its bounding box, depth, stored points (if leaf), and child nodes.
   */
  struct Node {
    /**
     * @brief Constructs a node with specified bounds and depth.
     * @param bounds The bounding box of the node.
     * @param depth The depth of the node in the tree.
     * @param parent Pointer to the parent node (Optional, can be nullptr).
     */
    Node(const AxisAlignedBoundingBox& bounds, uint32_t depth, Node* parent = nullptr);

    static constexpr uint32_t kNumChildren{8};

    AxisAlignedBoundingBox aabb_;
    Vector center_;
    uint32_t depth_{0};
    Voxel point_;                                               ///< Only used when leaf.
    std::array<std::unique_ptr<Node>, kNumChildren> children_;  ///< Null if not created.
    Node* parent_{nullptr};                                     ///< Optional pointer to parent node for bottom-up traversal.
    // We maintain an explicit isLeaf_ flag to avoid having to check all children when determining if a node is a leaf.
    // TODO: We could also maintain a count of points in the subtree to allow for more efficient pruning.
    bool isLeaf_{true};
  };

  /**
   * @brief Constructs an octree with the specified parameters.
   * @param parameters Configuration parameters for the octree.
   */
  explicit Octree(Parameters parameters);

  /**
   * @brief Clears the octree, removing all points and resetting the root node.
   */
  void clear();

  /**
   * @brief Insert an entry. Returns false if outside root bounds.
   * @param point The point to insert.
   * @return True if the point was successfully inserted, false otherwise.
   */
  bool insert(Voxel point);

  /**
   * @brief Recursively inserts a point into the octree starting from the given node.
   *
   * This method attempts to insert the provided point into the specified node.
   * If the node is a leaf and has not reached the maximum allowed points, the point is added directly.
   * If the node exceeds the maximum points per node, it is split into child nodes and the points are redistributed.
   * If the node is not a leaf, the method determines the appropriate child octant for the point and recursively inserts it.
   * The recursion continues until the maximum depth is reached, at which point the point is stored in the leaf node.
   *
   * @param node Reference to the current node where the insertion is attempted.
   * @param point The point to insert (moved for efficiency).
   * @return True if the point was successfully inserted, false otherwise.
   */
  bool insertRecursive(Node& node, Voxel&& point);

  /**
   * @brief Splits a leaf node into child nodes and redistributes its points.
   *
   * This function creates 8 child nodes for the given node, each representing an octant of the node's bounding box.
   * All points stored in the node are redistributed to the appropriate child nodes based on their position.
   * After splitting, the node becomes an internal node and no longer stores points directly.
   *
   * @param node Reference to the node to be split.
   */
  void split(Node& node);

  /**
   * @brief Computes the child index (octant) for a point relative to a center.
   *
   * The octree divides space into 8 regions (octants) at each node.
   * This function determines which octant a given point belongs to,
   * by comparing each coordinate (x, y, z) of the point to the center.
   * The result is a 3-bit integer: (x << 2 | y << 1 | z).
   *
   * @param point The point to classify.
   * @param center The center of the current node's bounding box.
   * @return The octant index [0, 7] where the point belongs.
   */
  static int computeChildIndex(const Vector& point, const Vector& center);

  /**
   * @brief Computes the bounding box for a child node given its parent and index.
   * @param parentBox The bounding box of the parent node.
   * @param idx The child index (octant).
   * @return The bounding box for the specified child node.
   */
  static AxisAlignedBoundingBox computeChildBounds(const AxisAlignedBoundingBox& parentBox, int idx);

  /**
   * @brief Collect ALL points stored in leaf nodes.
   *
   * Optionally restricts to points inside @p region. For speed, traversal prunes
   * subtrees whose node bounds do not intersect the region.
   *
   * @param region Optional region filter (AABB in world coordinates).
   * @return Mutable pointers to points (stable as long as the tree is not modified).
   */
  std::vector<Voxel*> collectLeafPoints(const std::optional<AxisAlignedBoundingBox>& region = std::nullopt) const;

  /**
   * @brief Recursively collects pointers to points stored in the leaf nodes of the octree.
   *
   * This function traverses the octree starting from the given node, and collects pointers to all points
   * contained in leaf nodes that intersect with the specified region (if provided). If no region is specified,
   * all points in the leaf nodes are collected. The collected pointers are appended to the output vector.
   *
   * @param node      The current node in the octree to process.
   * @param region    Optional axis-aligned bounding box specifying the region of interest.
   *                  If provided, only points within this region are collected.
   * @param out       Pointer to a vector where pointers to the collected points will be stored.
   *
   * @note The function prunes subtrees whose bounding boxes do not intersect the specified region,
   *       improving efficiency when a region is provided.
   */
  static void collectLeafPointsRecursive(Octree::Node& node, const std::optional<AxisAlignedBoundingBox>& region, std::vector<Voxel*>* out);

  Parameters parameters_;
  std::unique_ptr<Node> root_;
  size_t numPoints_{0};
};

}  // namespace spatial_atlas::slam::octree
