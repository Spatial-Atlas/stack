#include "visualization_utils_ros2/PointCloudDisplay.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>

#include <OgreColourValue.h>
#include <OgreQuaternion.h>
#include <OgreVector3.h>

#include <pluginlib/class_list_macros.hpp>

#include <rviz_common/display_context.hpp>
#include <rviz_common/frame_manager_iface.hpp>
#include <rviz_common/properties/status_property.hpp>

namespace visualization_utils_ros2 {

static bool isFinite3D(const float x, const float y, const float z) {
  return std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
}

PointCloudDisplay::PointCloudDisplay()
    : pointSizeProperty_(new rviz_common::properties::FloatProperty("Point Size", 0.03, "Rendered point size in meters.", this,
                                                                    SLOT(updateVisualProperties()), this)),
      pointStyleProperty_(new rviz_common::properties::EnumProperty("Point Style", "Squares", "Rendering style for each point.", this,
                                                                    SLOT(updateVisualProperties()), this)),
      pointColorProperty_(new rviz_common::properties::ColorProperty(
          "Point Color", QColor(255, 255, 255), "Color used for all rendered points.", this, SLOT(updateVisualProperties()), this)),
      pointAlphaProperty_(new rviz_common::properties::FloatProperty("Point Alpha", 1.0, "Global alpha multiplier applied to all points.",
                                                                     this, SLOT(updateVisualProperties()), this)),
      drawNormalsProperty_(new rviz_common::properties::BoolProperty("Draw Normals", false,
                                                                     "Draw normals from normal_x, normal_y, normal_z fields if available.",
                                                                     this, SLOT(updateVisualProperties()), this)),
      normalScaleProperty_(new rviz_common::properties::FloatProperty("Normal Scale", 0.1, "Multiplier applied to incoming normal vectors.",
                                                                      drawNormalsProperty_, SLOT(updateVisualProperties()), this)),
      normalWidthProperty_(new rviz_common::properties::FloatProperty("Normal Width", 0.01, "Line width of normal glyphs.",
                                                                      drawNormalsProperty_, SLOT(updateVisualProperties()), this)),
      normalColorProperty_(new rviz_common::properties::ColorProperty("Normal Color", QColor(255, 128, 0),
                                                                      "Color used to render normal vectors.", drawNormalsProperty_,
                                                                      SLOT(updateVisualProperties()), this)) {
  // Set reasonable limits for properties
  pointSizeProperty_->setMin(0.001);
  pointSizeProperty_->setMax(10.0);
  pointAlphaProperty_->setMin(0.0);
  pointAlphaProperty_->setMax(1.0);
  normalScaleProperty_->setMin(0.0);
  normalScaleProperty_->setMax(10.0);
  normalWidthProperty_->setMin(0.0001);
  normalWidthProperty_->setMax(1.0);

  // Populate point style options
  pointStyleProperty_->addOption("Points", rviz_rendering::PointCloud::RM_POINTS);
  pointStyleProperty_->addOption("Squares", rviz_rendering::PointCloud::RM_SQUARES);
  pointStyleProperty_->addOption("Spheres", rviz_rendering::PointCloud::RM_SPHERES);
  pointStyleProperty_->addOption("Boxes", rviz_rendering::PointCloud::RM_BOXES);
}

PointCloudDisplay::~PointCloudDisplay() = default;

void PointCloudDisplay::onInitialize() {
  MessageFilterDisplay::onInitialize();

  pointCloud_ = std::make_unique<rviz_rendering::PointCloud>();
  scene_node_->attachObject(pointCloud_.get());

  // We rely on a billboard line, as it allows batch rendering of lines with properties such as length, thickness, etc.
  normalLines_ = std::make_unique<rviz_rendering::BillboardLine>(context_->getSceneManager(), scene_node_);
  normalLines_->setMaxPointsPerLine(2);

  updateVisualProperties();
}

void PointCloudDisplay::reset() {
  MessageFilterDisplay::reset();

  if (pointCloud_) {
    pointCloud_->clearAndRemoveAllPoints();
  }

  if (normalLines_) {
    normalLines_->clear();
    normalLines_->setNumLines(0U);
  }
}

void PointCloudDisplay::processMessage(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
  if (!updateSceneNodeTransform(*msg)) {
    return;
  }

  // Extract the byte offsets for x, y, z, normal_x, normal_y, normal_z fields. We need these to correctly parse the binary point data.
  const FieldOffsets fieldOffsets{parseFieldOffsets(*msg)};
  if (fieldOffsets.x < 0 || fieldOffsets.y < 0 || fieldOffsets.z < 0) {
    setStatus(rviz_common::properties::StatusProperty::Error, "PointCloud", "PointCloud2 message is missing x/y/z fields.");
    pointCloud_->clearAndRemoveAllPoints();
    normalLines_->clear();
    normalLines_->setNumLines(0U);
    return;
  }

  // Check if normals are available
  const bool hasNormals{fieldOffsets.normalX >= 0 && fieldOffsets.normalY >= 0 && fieldOffsets.normalZ >= 0};
  setStatus(rviz_common::properties::StatusProperty::Ok, "Schema", hasNormals ? "XYZ + normals" : "XYZ only");

  // Draw points
  const QColor pointQColor{pointColorProperty_->getColor()};
  const Ogre::ColourValue pointColorOgre(pointQColor.redF(), pointQColor.greenF(), pointQColor.blueF(), 1.0F);
  const bool drawNormals{drawNormalsProperty_->getBool()};
  const float alpha{pointAlphaProperty_->getFloat()};
  const float normalScale{normalScaleProperty_->getFloat()};

  Ogre::ColourValue normalColorOgre(1.0F, 1.0F, 1.0F, 1.0F);
  if (drawNormals) {
    const QColor normalQColor{normalColorProperty_->getColor()};
    normalColorOgre = Ogre::ColourValue(normalQColor.redF(), normalQColor.greenF(), normalQColor.blueF(), 1.0F);
  }

  rebuildGeometry(*msg, fieldOffsets, pointColorOgre, alpha, drawNormals, normalScale, normalColorOgre);
}

PointCloudDisplay::FieldOffsets PointCloudDisplay::parseFieldOffsets(const sensor_msgs::msg::PointCloud2& msg) {
  FieldOffsets fieldOffsets;
  for (const auto& field : msg.fields) {
    if (field.name == "x") {
      fieldOffsets.x = static_cast<int>(field.offset);
    } else if (field.name == "y") {
      fieldOffsets.y = static_cast<int>(field.offset);
    } else if (field.name == "z") {
      fieldOffsets.z = static_cast<int>(field.offset);
    } else if (field.name == "normal_x") {
      fieldOffsets.normalX = static_cast<int>(field.offset);
    } else if (field.name == "normal_y") {
      fieldOffsets.normalY = static_cast<int>(field.offset);
    } else if (field.name == "normal_z") {
      fieldOffsets.normalZ = static_cast<int>(field.offset);
    }
  }

  return fieldOffsets;
}

bool PointCloudDisplay::updateSceneNodeTransform(const sensor_msgs::msg::PointCloud2& msg) {
  Ogre::Vector3 position;
  Ogre::Quaternion orientation;
  if (!context_->getFrameManager()->getTransform(msg.header, position, orientation)) {
    setMissingTransformToFixedFrame(msg.header.frame_id);
    pointCloud_->clearAndRemoveAllPoints();
    normalLines_->clear();
    normalLines_->setNumLines(0U);
    return false;
  }

  scene_node_->setPosition(position);
  scene_node_->setOrientation(orientation);
  setStatus(rviz_common::properties::StatusProperty::Ok, "Transform", "Transform OK");
  return true;
}

void PointCloudDisplay::rebuildGeometry(const sensor_msgs::msg::PointCloud2& msg, const FieldOffsets& fieldOffsets,
                                        const Ogre::ColourValue& pointColorOgre, const float alpha, const bool drawNormals,
                                        const float normalScale, const Ogre::ColourValue& normalColorOgre) {
  const bool normalsAvailable{fieldOffsets.normalX >= 0 && fieldOffsets.normalY >= 0 && fieldOffsets.normalZ >= 0};
  const bool normalsEnabledByScale{normalScale > 0.0F};
  const bool shouldDrawNormals{drawNormals && normalsAvailable && normalsEnabledByScale};

  // Clear existing visualization.
  pointCloud_->clearAndRemoveAllPoints();
  normalLines_->clear();
  if (shouldDrawNormals) {
    normalLines_->setLineWidth(normalWidthProperty_->getFloat());
  }

  // Pre-allocate memory for points and normals.
  const std::size_t pointCount{static_cast<std::size_t>(msg.width) * static_cast<std::size_t>(msg.height)};
  std::vector<rviz_rendering::PointCloud::Point> points;
  points.reserve(pointCount);
  normalLines_->setNumLines(shouldDrawNormals ? static_cast<uint32_t>(pointCount) : 0U);

  std::size_t normalsDrawn{0};
  for (std::size_t pointIndex = 0; pointIndex < pointCount; ++pointIndex) {
    // Collect points
    const uint8_t* pointData{&msg.data[pointIndex * msg.point_step]};

    float x = 0.0F;
    float y = 0.0F;
    float z = 0.0F;
    std::memcpy(&x, pointData + fieldOffsets.x, sizeof(float));
    std::memcpy(&y, pointData + fieldOffsets.y, sizeof(float));
    std::memcpy(&z, pointData + fieldOffsets.z, sizeof(float));

    if (!isFinite3D(x, y, z)) {
      continue;
    }

    rviz_rendering::PointCloud::Point point;
    point.position = Ogre::Vector3(x, y, z);
    point.setColor(pointColorOgre.r, pointColorOgre.g, pointColorOgre.b, alpha);
    points.push_back(point);

    // Collect normals
    if (!shouldDrawNormals) {
      continue;
    }

    float nx = 0.0F;
    float ny = 0.0F;
    float nz = 0.0F;
    std::memcpy(&nx, pointData + fieldOffsets.normalX, sizeof(float));
    std::memcpy(&ny, pointData + fieldOffsets.normalY, sizeof(float));
    std::memcpy(&nz, pointData + fieldOffsets.normalZ, sizeof(float));

    if (!isFinite3D(nx, ny, nz)) {
      continue;
    }

    const float normSquared{nx * nx + ny * ny + nz * nz};
    if (normSquared < std::numeric_limits<float>::epsilon()) {
      continue;
    }

    const Ogre::Vector3 start(x, y, z);
    const Ogre::Vector3 normal(nx, ny, nz);
    const Ogre::Vector3 end{start + normalScale * normal};

    // RViz' billboard lines lack an API for bulk-drawing, so we have to add each normal as a separate line.
    normalLines_->addPoint(start, normalColorOgre);
    normalLines_->addPoint(end, normalColorOgre);
    normalLines_->finishLine();
    ++normalsDrawn;
  }

  // Draw points
  // RViz' point cloud API allows bulk-adding points, so we can add all points in one call.
  pointCloud_->addPoints(points.begin(), points.end());

  pointCloud_->setRenderMode(static_cast<rviz_rendering::PointCloud::RenderMode>(pointStyleProperty_->getOptionInt()));
  const float pointSize{pointSizeProperty_->getFloat()};
  pointCloud_->setDimensions(pointSize, pointSize, pointSize);
  pointCloud_->setAlpha(alpha);

  // Update status
  setStatus(rviz_common::properties::StatusProperty::Ok, "PointCloud", QString("Rendered %1 points").arg(points.size()));

  // Draw normals
  if (!drawNormals) {
    setStatus(rviz_common::properties::StatusProperty::Ok, "Normals", "Disabled");
    return;
  }

  if (!normalsAvailable) {
    setStatus(rviz_common::properties::StatusProperty::Warn, "Normals",
              "Normals requested, but normal_x/normal_y/normal_z fields are not available.");
    return;
  }

  if (!normalsEnabledByScale) {
    setStatus(rviz_common::properties::StatusProperty::Ok, "Normals", "Normal scale is 0.0, normals are hidden.");
    return;
  }

  setStatus(rviz_common::properties::StatusProperty::Ok, "Normals", QString("Rendered %1 normal vectors").arg(normalsDrawn));
}

void PointCloudDisplay::updateVisualProperties() {
  if (pointCloud_) {
    pointCloud_->setRenderMode(static_cast<rviz_rendering::PointCloud::RenderMode>(pointStyleProperty_->getOptionInt()));

    const float pointSize{pointSizeProperty_->getFloat()};
    pointCloud_->setDimensions(pointSize, pointSize, pointSize);

    pointCloud_->setAlpha(pointAlphaProperty_->getFloat());
  }

  if (normalLines_) {
    normalLines_->setLineWidth(normalWidthProperty_->getFloat());
    normalLines_->getSceneNode()->setVisible(drawNormalsProperty_->getBool());
  }

  context_->queueRender();
}

}  // namespace visualization_utils_ros2

PLUGINLIB_EXPORT_CLASS(visualization_utils_ros2::PointCloudDisplay, rviz_common::Display)
