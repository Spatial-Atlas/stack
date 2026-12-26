#pragma once

#include <pointmatcher/PointMatcher.h>

#include <rclcpp/time.hpp>

#include <sensor_msgs/msg/point_cloud2.hpp>

namespace pointmatcher_ros
{
template<typename T>
sensor_msgs::msg::PointCloud2 pointMatcherCloudToRosMsg(const typename PointMatcher<T>::DataPoints& pmCloud, const std::string& frame_id,
                                                        const rclcpp::Time& stamp);
} // namespace pointmatcher_ros
