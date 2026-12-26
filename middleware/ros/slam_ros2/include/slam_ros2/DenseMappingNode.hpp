#pragma once

#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include <rclcpp/node.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/service.hpp>
#include <rclcpp/subscription.hpp>
#include <rclcpp/timer.hpp>

#include <file_handling_ros2_msgs/srv/load_file.hpp>
#include <file_handling_ros2_msgs/srv/save_file.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <slam_ros2_msgs/msg/generic_operation_mode_stamped.hpp>
#include <slam_ros2_msgs/srv/switch_generic_operation_mode.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <sensors/PointCloudStamped.hpp>

#include <slam/data_structures/Map.hpp>
#include <slam/data_structures/typedefs.hpp>
#include <slam/enumerations/GenericOperationMode.hpp>
#include <slam/file_handling/MapFileManager.hpp>

namespace spatial_atlas::slam::ros2 {

class DenseMappingNode : public rclcpp::Node {
 public:
  struct Parameters {
    std::string inputPointCloudTopic_{"/sensor/point_cloud"};
    double publishPeriodSeconds_{10.0};
    double tfLookupTimeoutSeconds_{0.1};
  };

  DenseMappingNode(const std::string& nodeName, const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

  bool readParameters();
  void initTransport();

 private:
  void pointCloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
  void publishStatusDescriptorsTimerCallback();
  void publishOperationMode();
  void publishMapPointCloudTimerCallback();
  void publishMapPointCloud();
  void importMapFromFileServiceCallback(const std::shared_ptr<file_handling_ros2_msgs::srv::LoadFile::Request> request,
                                        std::shared_ptr<file_handling_ros2_msgs::srv::LoadFile::Response> response);
  void saveMapToFileServiceCallback(const std::shared_ptr<file_handling_ros2_msgs::srv::SaveFile::Request> request,
                                    std::shared_ptr<file_handling_ros2_msgs::srv::SaveFile::Response> response);
  void switchOperationModeServiceCallback(const std::shared_ptr<slam_ros2_msgs::srv::SwitchGenericOperationMode::Request> request,
                                          std::shared_ptr<slam_ros2_msgs::srv::SwitchGenericOperationMode::Response> response);

  std::optional<PointCloudStamped> transformPointCloudToMapFrame(PointCloudStamped pointCloudInSensorFrame) const;
  size_t integratePointCloudIntoMap(PointCloudStamped& pointCloudInMapFrame);

  Parameters parameters_;

  mutable std::mutex mutex_;
  GenericOperationMode operationMode_{GenericOperationMode::kActive};
  slam::Map map_;
  slam::MapFileManager mapFileManager_;

  // Subscribers
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pointCloudSubscriber_;

  // Services
  rclcpp::Service<file_handling_ros2_msgs::srv::LoadFile>::SharedPtr importMapFromFileService_;
  rclcpp::Service<file_handling_ros2_msgs::srv::SaveFile>::SharedPtr saveMapToFileService_;
  rclcpp::Service<slam_ros2_msgs::srv::SwitchGenericOperationMode>::SharedPtr switchOperationModeService_;

  // Publishers
  rclcpp::TimerBase::SharedPtr mapPointCloudPublishTimer_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr mapPointCloudPublisher_;
  rclcpp::TimerBase::SharedPtr statusDescriptorsPublishTimer_;
  rclcpp::Publisher<slam_ros2_msgs::msg::GenericOperationModeStamped>::SharedPtr operationModePublisher_;
  std::optional<size_t> lastPublishedPointCount_{std::nullopt};

  std::unique_ptr<tf2_ros::Buffer> tfBuffer_;
  std::unique_ptr<tf2_ros::TransformListener> tfListener_;
};

}  // namespace spatial_atlas::slam::ros2
