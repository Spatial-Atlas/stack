#include "slam/data_structures/octree/Octree.hpp"

#include <cmath>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

#include <pointmatcher/PointMatcher.h>

#include <logging/EventSink.hpp>

#include "slam/data_structures/octree/Knn.hpp"
#include "slam/data_structures/typedefs.hpp"

namespace spatial_atlas::slam::octree {

Octree::Parameters::Parameters(AxisAlignedBoundingBox rootBounds, float resolution)
    : rootAabb_(std::move(rootBounds)), maxDepth_(computeMaxDepth(rootAabb_, resolution)), resolution_(resolution) {
  if (maxDepth_ == 0) {
    throw std::invalid_argument("maxDepth must be greater than 0.");
  }
}

uint32_t Octree::Parameters::computeMaxDepth(const AxisAlignedBoundingBox& bounds, const float resolution) {
  // Reference: https://docs-automate.dronedeploy.com/robotics-toolkit/agent-plugins/map/voxels/
  // Given the side length of an octree B, its depth D, and resolution R, we have
  //    B = (2^D) * R
  // so
  //    D = ceil(log2(B / R))
  // We take the ceiling of this to get an integer depth.
  const FloatingPointType maxDepthAsFloat{std::ceil(std::log2((bounds.max_.x_ - bounds.min_.x_) / resolution))};
  const uint32_t maxDepth{static_cast<uint32_t>(maxDepthAsFloat)};

  logging::log(EventSeverity::kDebug, "Octree max depth estimated as " + std::to_string(maxDepth) + " for resolution " +
                                          std::to_string(resolution) + "m and side length " +
                                          std::to_string(bounds.max_.x_ - bounds.min_.x_) + "m");

  return maxDepth;
}

Octree::Node::Node(const AxisAlignedBoundingBox& bounds, uint32_t depth, Node* parent)
    : aabb_(bounds), center_(bounds.center()), depth_(depth), parent_(parent) {
}

Octree::Octree(Parameters parameters)
    : parameters_(std::move(parameters)), root_(std::make_unique<Node>(parameters_.rootAabb_, 0u, nullptr)) {}

void Octree::clear() {
  root_ = std::make_unique<Node>(parameters_.rootAabb_, 0u, nullptr);
  numPoints_ = 0u;
}

bool Octree::insert(Voxel point) {
  if (!parameters_.rootAabb_.contains(point.position_)) {
    return false;
  }
  if (!insertRecursive(*root_, std::move(point))) {
    return false;
  }

  ++numPoints_;
  return true;
}

bool Octree::insertRecursive(Node& node, Voxel&& point) {
  if (!node.aabb_.contains(point.position_)) {
    return false;
  }

  if (node.depth_ > parameters_.maxDepth_) {
    // We return immediately, and do not attempt to insert or sub-divide.
    return false;
  }

  if (node.depth_ == parameters_.maxDepth_) {
    // At max depth, add point to the current node.
    node.point_ = std::move(point);
    return true;
  }

  /* Case - Leaf node */
  if (node.isLeaf_) {
    node.point_ = std::move(point);

    // Otherwise, we need to split this node and redistribute points.
    // Note that we don't split the leaf if we are at max depth.
    if (node.depth_ + 1 <= parameters_.maxDepth_) {
      node.point_ = std::move(point);
      split(node);
      return true;
    }

    return false;
  }

  /* Case - New node */
  const int childIndex{computeChildIndex(point.position_, node.center_)};
  if (!node.children_.at(childIndex)) {
    node.children_.at(childIndex) = std::make_unique<Node>(computeChildBounds(node.aabb_, childIndex), node.depth_ + 1, &node);
  }
  return insertRecursive(*node.children_.at(childIndex), std::move(point));
}

void Octree::split(Node& node) {
  // Convert node to internal.
  node.isLeaf_ = false;

  // Compute the index of the new child node where the point should go based on its position relative to the node center.
  const int childIndex{computeChildIndex(node.point_.position_, node.center_)};

  // If the new child node doesn't exist yet, create it with the appropriate bounding box.
  if (!node.children_.at(childIndex)) {
    node.children_.at(childIndex) = std::make_unique<Node>(computeChildBounds(node.aabb_, childIndex), node.depth_ + 1, &node);
  }

  // Move the point into the appropriate child node.
  // Note that we don't allow points to remain in the parent node after splitting and
  // we reject points if the max depth or max points per node is exceeded.
  insertRecursive(*node.children_.at(childIndex), std::move(node.point_));
}

std::vector<Voxel*> Octree::collectLeafPoints(const std::optional<AxisAlignedBoundingBox>& region) const {
  std::vector<Voxel*> out;
  collectLeafPointsRecursive(*root_, region, &out);
  return out;
}

int Octree::computeChildIndex(const Vector& point, const Vector& center) {
  // Bitwise octant index: x,y,z comparisons against center.
  const int ix{(point.x_ >= center.x_) ? 1 : 0};  // 1 if point is on or right of center.x_
  const int iy{(point.y_ >= center.y_) ? 1 : 0};  // 1 if point is on or above center.y_
  const int iz{(point.z_ >= center.z_) ? 1 : 0};  // 1 if point is on or in front of center.z_

  // Combine bits to get octant index: (ix << 2) | (iy << 1) | iz
  // TODO is this Morton code? Should we move it to a separate function?
  return (ix << 2) | (iy << 1) | iz;
}

AxisAlignedBoundingBox Octree::computeChildBounds(const AxisAlignedBoundingBox& parentBox, int idx) {
  // Get the center of the parent bounding box.
  const Vector& center{parentBox.center()};

  // Decode the child index into x, y, z bits.
  // idx bits: (x<<2 | y<<1 | z)
  // TODO is this Morton code? Should we move it to a separate function?
  const bool highX{(idx & 4) != 0};  // True if child is in the high-x half
  const bool highY{(idx & 2) != 0};  // True if child is in the high-y half
  const bool highZ{(idx & 1) != 0};  // True if child is in the high-z half

  Vector childMin{parentBox.min_}, childMax{parentBox.max_};
  // Adjust the min/max bounds for each axis based on the child index.
  if (highX) {
    // Child is in the right half: update min.x to center.x
    childMin.x_ = center.x_;
  } else {
    // Child is in the left half: update max.x to center.x
    childMax.x_ = center.x_;
  }

  if (highY) {
    // Child is in the top half: update min.y to center.y
    childMin.y_ = center.y_;
  } else {
    // Child is in the bottom half: update max.y to center.y
    childMax.y_ = center.y_;
  }

  if (highZ) {
    // Child is in the front half: update min.z to center.z
    childMin.z_ = center.z_;
  } else {
    // Child is in the back half: update max.z to center.z
    childMax.z_ = center.z_;
  }

  // Return the bounding box for the specified child octant.
  return AxisAlignedBoundingBox{childMin, childMax};
}

bool intersectsAabb(const AxisAlignedBoundingBox& a, const AxisAlignedBoundingBox& b) {
  const bool sepX{(a.max_.x_ < b.min_.x_) || (a.min_.x_ > b.max_.x_)};
  const bool sepY{(a.max_.y_ < b.min_.y_) || (a.min_.y_ > b.max_.y_)};
  const bool sepZ{(a.max_.z_ < b.min_.z_) || (a.min_.z_ > b.max_.z_)};
  return !(sepX || sepY || sepZ);
}

void Octree::collectLeafPointsRecursive(Octree::Node& node, const std::optional<AxisAlignedBoundingBox>& region, std::vector<Voxel*>* out) {
  // If a region is specified, check if the node's bounding box intersects it.
  if (region) {
    // If node volume does not overlap region, skip this subtree.
    if (!intersectsAabb(node.aabb_, region.value())) {
      return;
    }
  }

  /* Node is internal */
  if (!node.isLeaf_) {
    // Recurse into all non-null children.
    for (auto& child : node.children_) {
      if (child) {
        collectLeafPointsRecursive(*child, region, out);
      }
    }
    return;
  }

  /* Node is a leaf */
  // Option A - No region specified: add all points in this leaf node.
  if (!region) {
    out->push_back(&node.point_);
    return;
  }

  // Option B - Region specified: only add points inside the region.
  if (region->contains(node.point_.position_)) {
    out->push_back(&node.point_);
  }
}

}  // namespace spatial_atlas::slam::octree
