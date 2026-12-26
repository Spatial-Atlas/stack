#pragma once

#include <memory>
#include <string>

#include <sensor_msgs/msg/point_cloud2.hpp>

#include <rviz_common/message_filter_display.hpp>
#include <rviz_common/properties/bool_property.hpp>
#include <rviz_common/properties/color_property.hpp>
#include <rviz_common/properties/enum_property.hpp>
#include <rviz_common/properties/float_property.hpp>
#include <rviz_rendering/objects/billboard_line.hpp>
#include <rviz_rendering/objects/point_cloud.hpp>

namespace visualization_utils_ros2 {

class PointCloudDisplay : public rviz_common::MessageFilterDisplay<sensor_msgs::msg::PointCloud2> {
  Q_OBJECT

 public:
  PointCloudDisplay();
  ~PointCloudDisplay() override;

 protected:
  void onInitialize() override;
  void reset() override;
  void processMessage(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) override;

 private Q_SLOTS:
  void updateVisualProperties();

 private:
  struct FieldOffsets {
    int x{-1};
    int y{-1};
    int z{-1};
    int normalX{-1};
    int normalY{-1};
    int normalZ{-1};
  };

  static FieldOffsets parseFieldOffsets(const sensor_msgs::msg::PointCloud2& msg);

  bool updateSceneNodeTransform(const sensor_msgs::msg::PointCloud2& msg);
  void rebuildGeometry(const sensor_msgs::msg::PointCloud2& msg, const FieldOffsets& fieldOffsets, const Ogre::ColourValue& pointColor,
                       float alpha, bool drawNormals, float normalScale, const Ogre::ColourValue& normalColor);

  rviz_common::properties::FloatProperty* pointSizeProperty_;
  rviz_common::properties::EnumProperty* pointStyleProperty_;
  rviz_common::properties::ColorProperty* pointColorProperty_;
  rviz_common::properties::FloatProperty* pointAlphaProperty_;

  rviz_common::properties::BoolProperty* drawNormalsProperty_;
  rviz_common::properties::FloatProperty* normalScaleProperty_;
  rviz_common::properties::FloatProperty* normalWidthProperty_;
  rviz_common::properties::ColorProperty* normalColorProperty_;

  std::unique_ptr<rviz_rendering::PointCloud> pointCloud_;
  std::unique_ptr<rviz_rendering::BillboardLine> normalLines_;
};

}  // namespace visualization_utils_ros2
