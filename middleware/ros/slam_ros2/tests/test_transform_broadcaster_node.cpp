#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <thread>

#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

#include <slam/kinematics/CoordinateFramesManager.hpp>

#include "slam_ros2/TransformBroadcasterNode.hpp"

namespace spatial_atlas::slam::ros2 {

std::string makeUniqueName(const std::string& prefix) {
  static std::atomic_uint64_t counter{0U};
  return prefix + "_" + std::to_string(counter.fetch_add(1U));
}

slam::CoordinateFrames configureCoordinateFramesForTransformBroadcasterNodeRosTest() {
  slam::CoordinateFramesManager::instance().clear();

  slam::CoordinateFrames testCoordinateFrames = slam::CoordinateFramesManager::instance().coordinateFrames();
  testCoordinateFrames.baseFrameId_ = makeUniqueName("base");
  testCoordinateFrames.lidarFrameId_ = makeUniqueName("lidar");
  testCoordinateFrames.imuFrameId_ = makeUniqueName("imu");
  testCoordinateFrames.gnss1FrameId_ = makeUniqueName("gnss1");
  testCoordinateFrames.gnss2FrameId_ = makeUniqueName("gnss2");
  testCoordinateFrames.mapFrameId_ = makeUniqueName("map");
  testCoordinateFrames.enuFrameId_ = makeUniqueName("enu");

  slam::FrameTransformTable staticTransformTable;
  staticTransformTable.emplace(
      slam::TransformSe3::buildTransformSymbol(testCoordinateFrames.baseFrameId_, testCoordinateFrames.lidarFrameId_),
      slam::TransformSe3(testCoordinateFrames.baseFrameId_, testCoordinateFrames.lidarFrameId_, slam::Vector3(1.0F, 0.0F, 0.0F),
                         slam::Quaternion::Identity()));
  staticTransformTable.emplace(
      slam::TransformSe3::buildTransformSymbol(testCoordinateFrames.baseFrameId_, testCoordinateFrames.imuFrameId_),
      slam::TransformSe3(testCoordinateFrames.baseFrameId_, testCoordinateFrames.imuFrameId_, slam::Vector3(0.0F, 2.0F, 0.0F),
                         slam::Quaternion::Identity()));
  staticTransformTable.emplace(
      slam::TransformSe3::buildTransformSymbol(testCoordinateFrames.baseFrameId_, testCoordinateFrames.gnss1FrameId_),
      slam::TransformSe3(testCoordinateFrames.baseFrameId_, testCoordinateFrames.gnss1FrameId_, slam::Vector3(0.3F, 0.0F, 0.0F),
                         slam::Quaternion::Identity()));
  staticTransformTable.emplace(
      slam::TransformSe3::buildTransformSymbol(testCoordinateFrames.baseFrameId_, testCoordinateFrames.gnss2FrameId_),
      slam::TransformSe3(testCoordinateFrames.baseFrameId_, testCoordinateFrames.gnss2FrameId_, slam::Vector3(-0.3F, 0.0F, 0.0F),
                         slam::Quaternion::Identity()));

  slam::CoordinateFramesManager::instance().setStaticTransformTable(testCoordinateFrames, staticTransformTable);
  return testCoordinateFrames;
}

geometry_msgs::msg::PoseStamped buildPoseStampedMessage(const std::string& frameId, const double x, const double y, const double z,
                                                        const double qw = 1.0, const double qx = 0.0, const double qy = 0.0,
                                                        const double qz = 0.0) {
  geometry_msgs::msg::PoseStamped msg;
  msg.header.frame_id = frameId;
  msg.header.stamp = rclcpp::Time(0, 0);
  msg.pose.position.x = x;
  msg.pose.position.y = y;
  msg.pose.position.z = z;
  msg.pose.orientation.w = qw;
  msg.pose.orientation.x = qx;
  msg.pose.orientation.y = qy;
  msg.pose.orientation.z = qz;
  return msg;
}

class TransformBroadcasterNodeRosTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    int argc = 0;
    rclcpp::init(argc, nullptr);
  }

  static void TearDownTestSuite() {
    rclcpp::shutdown();
  }

  void SetUp() override {
    ioNode_ = std::make_shared<rclcpp::Node>(makeUniqueName("transform_broadcaster_test_io"));
    tfBuffer_ = std::make_unique<tf2_ros::Buffer>(ioNode_->get_clock());
    tfListener_ = std::make_unique<tf2_ros::TransformListener>(*tfBuffer_, ioNode_, false);

    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(ioNode_);
  }

  void TearDown() override {
    slam::CoordinateFramesManager::instance().clear();
  }

  void createAndStartTransformBroadcasterNodeUnderTest() {
    transformBroadcasterNode_ = std::make_shared<TransformBroadcasterNode>(makeUniqueName("transform_broadcaster_node_test"));
    transformBroadcasterNode_->initTransport();
    executor_->add_node(transformBroadcasterNode_);
  }

  bool canLookupTransform(const std::string& parentFrameId, const std::string& childFrameId) const {
    try {
      tfBuffer_->lookupTransform(parentFrameId, childFrameId, tf2::TimePointZero);
      return true;
    } catch (const tf2::TransformException&) {
      return false;
    }
  }

  bool spinExecutorUntil(const std::function<bool()>& predicate, const std::chrono::milliseconds timeout) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      executor_->spin_some();
      if (predicate()) {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    executor_->spin_some();
    return predicate();
  }

  std::shared_ptr<rclcpp::Node> ioNode_;
  std::shared_ptr<TransformBroadcasterNode> transformBroadcasterNode_;
  std::unique_ptr<tf2_ros::Buffer> tfBuffer_;
  std::unique_ptr<tf2_ros::TransformListener> tfListener_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
};

TEST_F(TransformBroadcasterNodeRosTest, BroadcastsConfiguredStaticTransformsOnInit) {
  const auto coordinateFrames = configureCoordinateFramesForTransformBroadcasterNodeRosTest();
  createAndStartTransformBroadcasterNodeUnderTest();

  const bool didReceiveStaticTransforms = spinExecutorUntil(
      [&]() {
        return canLookupTransform(coordinateFrames.baseFrameId_, coordinateFrames.lidarFrameId_) &&
               canLookupTransform(coordinateFrames.baseFrameId_, coordinateFrames.imuFrameId_) &&
               canLookupTransform(coordinateFrames.baseFrameId_, coordinateFrames.gnss1FrameId_) &&
               canLookupTransform(coordinateFrames.baseFrameId_, coordinateFrames.gnss2FrameId_);
      },
      std::chrono::milliseconds(1500));
  ASSERT_TRUE(didReceiveStaticTransforms);

  const auto T_base_lidar = tfBuffer_->lookupTransform(coordinateFrames.baseFrameId_, coordinateFrames.lidarFrameId_, tf2::TimePointZero);
  const auto T_base_imu = tfBuffer_->lookupTransform(coordinateFrames.baseFrameId_, coordinateFrames.imuFrameId_, tf2::TimePointZero);
  EXPECT_NEAR(T_base_lidar.transform.translation.x, 1.0, 1e-6);
  EXPECT_NEAR(T_base_lidar.transform.translation.y, 0.0, 1e-6);
  EXPECT_NEAR(T_base_lidar.transform.translation.z, 0.0, 1e-6);
  EXPECT_NEAR(T_base_imu.transform.translation.x, 0.0, 1e-6);
  EXPECT_NEAR(T_base_imu.transform.translation.y, 2.0, 1e-6);
  EXPECT_NEAR(T_base_imu.transform.translation.z, 0.0, 1e-6);
}

TEST_F(TransformBroadcasterNodeRosTest, BroadcastsT_map_baseFromSlamPoseTopic) {
  const auto coordinateFrames = configureCoordinateFramesForTransformBroadcasterNodeRosTest();
  createAndStartTransformBroadcasterNodeUnderTest();

  auto T_map_base_publisher = ioNode_->create_publisher<geometry_msgs::msg::PoseStamped>("/slam/trajectory/T_map_robot", 10);
  const auto T_map_base_msg = buildPoseStampedMessage(coordinateFrames.mapFrameId_, 3.2, -1.5, 0.7, 1.0, 0.0, 0.0, 0.0);

  const bool didReceiveT_map_base = spinExecutorUntil(
      [&]() {
        T_map_base_publisher->publish(T_map_base_msg);
        return canLookupTransform(coordinateFrames.mapFrameId_, coordinateFrames.baseFrameId_);
      },
      std::chrono::milliseconds(1500));
  ASSERT_TRUE(didReceiveT_map_base);

  const auto T_map_base = tfBuffer_->lookupTransform(coordinateFrames.mapFrameId_, coordinateFrames.baseFrameId_, tf2::TimePointZero);
  EXPECT_NEAR(T_map_base.transform.translation.x, 3.2, 1e-6);
  EXPECT_NEAR(T_map_base.transform.translation.y, -1.5, 1e-6);
  EXPECT_NEAR(T_map_base.transform.translation.z, 0.7, 1e-6);
}

TEST_F(TransformBroadcasterNodeRosTest, BroadcastsT_enu_mapFromGlobalPoseTopic) {
  const auto coordinateFrames = configureCoordinateFramesForTransformBroadcasterNodeRosTest();
  createAndStartTransformBroadcasterNodeUnderTest();

  auto T_enu_map_publisher = ioNode_->create_publisher<geometry_msgs::msg::PoseStamped>("/trajectory_fuser/trajectory/T_enu_map", 10);
  const auto T_enu_map_msg = buildPoseStampedMessage(coordinateFrames.enuFrameId_, -4.0, 2.0, 0.0, 1.0, 0.0, 0.0, 0.0);

  const bool didReceiveT_enu_map = spinExecutorUntil(
      [&]() {
        T_enu_map_publisher->publish(T_enu_map_msg);
        return canLookupTransform(coordinateFrames.enuFrameId_, coordinateFrames.mapFrameId_);
      },
      std::chrono::milliseconds(1500));
  ASSERT_TRUE(didReceiveT_enu_map);

  const auto T_enu_map = tfBuffer_->lookupTransform(coordinateFrames.enuFrameId_, coordinateFrames.mapFrameId_, tf2::TimePointZero);
  EXPECT_NEAR(T_enu_map.transform.translation.x, -4.0, 1e-6);
  EXPECT_NEAR(T_enu_map.transform.translation.y, 2.0, 1e-6);
  EXPECT_NEAR(T_enu_map.transform.translation.z, 0.0, 1e-6);
}

TEST_F(TransformBroadcasterNodeRosTest, DoesNotBroadcastT_enu_baseFromRobotPoseTopicToAvoidDoubleParent) {
  const auto coordinateFrames = configureCoordinateFramesForTransformBroadcasterNodeRosTest();
  createAndStartTransformBroadcasterNodeUnderTest();

  auto T_enu_base_publisher = ioNode_->create_publisher<geometry_msgs::msg::PoseStamped>("/trajectory_fuser/trajectory/T_enu_robot", 10);
  const auto T_enu_base_msg = buildPoseStampedMessage(coordinateFrames.enuFrameId_, 1.0, 1.0, 0.0, 1.0, 0.0, 0.0, 0.0);

  const bool didUnexpectedlyReceiveT_enu_base = spinExecutorUntil(
      [&]() {
        T_enu_base_publisher->publish(T_enu_base_msg);
        return canLookupTransform(coordinateFrames.enuFrameId_, coordinateFrames.baseFrameId_);
      },
      std::chrono::milliseconds(500));

  EXPECT_FALSE(didUnexpectedlyReceiveT_enu_base);
}

TEST_F(TransformBroadcasterNodeRosTest, PublishesLatchedIdentityCoordinateFrameOrigins) {
  const auto coordinateFrames = configureCoordinateFramesForTransformBroadcasterNodeRosTest();
  createAndStartTransformBroadcasterNodeUnderTest();

  // Create subscriptions after init to verify transient local (latched) delivery.
  rclcpp::QoS latchedQoS(1);
  latchedQoS.reliable();
  latchedQoS.transient_local();

  bool T_map_originReceived = false;
  bool T_enu_originReceived = false;
  geometry_msgs::msg::PoseStamped T_map_originMsg;
  geometry_msgs::msg::PoseStamped T_enu_originMsg;

  auto T_map_originSubscriber = ioNode_->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/transform_broadcaster/coordinate_frames/T_map_origin", latchedQoS, [&](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        T_map_originMsg = *msg;
        T_map_originReceived = true;
      });
  auto T_enu_originSubscriber = ioNode_->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/transform_broadcaster/coordinate_frames/T_enu_origin", latchedQoS, [&](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        T_enu_originMsg = *msg;
        T_enu_originReceived = true;
      });

  const bool didReceiveOrigins =
      spinExecutorUntil([&]() { return T_map_originReceived && T_enu_originReceived; }, std::chrono::milliseconds(1500));
  ASSERT_TRUE(didReceiveOrigins);
  ASSERT_NE(T_map_originSubscriber, nullptr);
  ASSERT_NE(T_enu_originSubscriber, nullptr);

  EXPECT_EQ(T_map_originMsg.header.frame_id, coordinateFrames.mapFrameId_);
  EXPECT_NEAR(T_map_originMsg.pose.position.x, 0.0, 1e-6);
  EXPECT_NEAR(T_map_originMsg.pose.position.y, 0.0, 1e-6);
  EXPECT_NEAR(T_map_originMsg.pose.position.z, 0.0, 1e-6);
  EXPECT_NEAR(T_map_originMsg.pose.orientation.w, 1.0, 1e-6);
  EXPECT_NEAR(T_map_originMsg.pose.orientation.x, 0.0, 1e-6);
  EXPECT_NEAR(T_map_originMsg.pose.orientation.y, 0.0, 1e-6);
  EXPECT_NEAR(T_map_originMsg.pose.orientation.z, 0.0, 1e-6);

  EXPECT_EQ(T_enu_originMsg.header.frame_id, coordinateFrames.enuFrameId_);
  EXPECT_NEAR(T_enu_originMsg.pose.position.x, 0.0, 1e-6);
  EXPECT_NEAR(T_enu_originMsg.pose.position.y, 0.0, 1e-6);
  EXPECT_NEAR(T_enu_originMsg.pose.position.z, 0.0, 1e-6);
  EXPECT_NEAR(T_enu_originMsg.pose.orientation.w, 1.0, 1e-6);
  EXPECT_NEAR(T_enu_originMsg.pose.orientation.x, 0.0, 1e-6);
  EXPECT_NEAR(T_enu_originMsg.pose.orientation.y, 0.0, 1e-6);
  EXPECT_NEAR(T_enu_originMsg.pose.orientation.z, 0.0, 1e-6);
}

}  // namespace spatial_atlas::slam::ros2
