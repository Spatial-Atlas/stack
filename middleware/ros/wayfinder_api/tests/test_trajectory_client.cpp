#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <memory>
#include <thread>

#include <geodetic_ros2_msgs/msg/geodetic_frame_metadata.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <kinematics_ros2_msgs/msg/traj_point.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>

#include "wayfinder_api/TopicRegistry.hpp"
#include "wayfinder_api/TrajectoryClient.hpp"

namespace spatial_atlas::wayfinder_api {

class TrajectoryClientTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    if (!rclcpp::ok()) {
      int argc = 0;
      char** argv = nullptr;
      rclcpp::init(argc, argv);
    }
  }

  static void TearDownTestSuite() {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }
};

TEST_F(TrajectoryClientTest, WaitForOne_T_map_robotReturnsDeserializedTransform) {
  const std::string kNodeName{"trajectory_client_wait_for_one_transform_test"};
  const std::string kPublisherNodeName{"trajectory_client_wait_for_one_transform_publisher_test"};
  const std::string kFrameMap{"map"};
  const std::string kFrameRobot{"robot"};
  const double kPositionX{1.25};
  const double kPositionY{-2.5};
  const double kPositionZ{3.75};
  const std::chrono::milliseconds kPublishDelay(50);
  const std::chrono::milliseconds kPublishPeriod(30);
  int publishIterations = 8;

  const auto topicName = findSlamTopic(SlamTopics::T_map_robot);
  ASSERT_TRUE(topicName.has_value());

  auto node = std::make_shared<rclcpp::Node>(kNodeName);
  auto publisherNode = std::make_shared<rclcpp::Node>(kPublisherNodeName);
  auto publisher = publisherNode->create_publisher<geometry_msgs::msg::PoseStamped>(topicName.value(), 10);
  TrajectoryClient trajectoryClient(node);

  geometry_msgs::msg::PoseStamped msg;
  msg.header.frame_id = kFrameMap;
  msg.pose.position.x = kPositionX;
  msg.pose.position.y = kPositionY;
  msg.pose.position.z = kPositionZ;
  msg.pose.orientation.w = 1.0;

  std::thread publisherThread([publisher, msg, kPublishDelay, kPublishPeriod, publishIterations]() {
    std::this_thread::sleep_for(kPublishDelay);
    for (int i = 0; i < publishIterations; ++i) {
      publisher->publish(msg);
      std::this_thread::sleep_for(kPublishPeriod);
    }
  });

  const auto received = trajectoryClient.waitForOne_T_map_robot(std::chrono::seconds(1));

  publisherThread.join();

  ASSERT_TRUE(received.has_value());
  EXPECT_EQ(received->parentFrameId_, kFrameMap);
  EXPECT_EQ(received->childFrameId_, kFrameRobot);
  EXPECT_NEAR(received->translation_.x(), static_cast<float>(kPositionX), 1e-6F);
  EXPECT_NEAR(received->translation_.y(), static_cast<float>(kPositionY), 1e-6F);
  EXPECT_NEAR(received->translation_.z(), static_cast<float>(kPositionZ), 1e-6F);
}

TEST_F(TrajectoryClientTest, WaitForOne_TrajP_map_robotReturnsDeserializedTrajPoint) {
  const std::string kNodeName{"trajectory_client_wait_for_one_trajpoint_test"};
  const std::string kPublisherNodeName{"trajectory_client_wait_for_one_trajpoint_publisher_test"};
  const std::string kFrameMap{"map"};
  const std::string kFrameRobot{"robot"};
  const double kPositionX{4.0};
  const double kPositionY{-1.0};
  const double kPositionZ{0.5};
  const std::chrono::milliseconds kPublishDelay(50);
  const std::chrono::milliseconds kPublishPeriod(30);
  int publishIterations = 8;

  const auto topicName = findSlamTopic(SlamTopics::TrajP_map_robot);
  ASSERT_TRUE(topicName.has_value());

  auto node = std::make_shared<rclcpp::Node>(kNodeName);
  auto publisherNode = std::make_shared<rclcpp::Node>(kPublisherNodeName);
  auto publisher = publisherNode->create_publisher<kinematics_ros2_msgs::msg::TrajPoint>(topicName.value(), 10);
  TrajectoryClient trajectoryClient(node);

  kinematics_ros2_msgs::msg::TrajPoint msg;
  msg.parent_frame_id = kFrameMap;
  msg.child_frame_id = kFrameRobot;
  msg.position.x = kPositionX;
  msg.position.y = kPositionY;
  msg.position.z = kPositionZ;
  msg.orientation.w = 1.0;

  std::thread publisherThread([publisher, msg, kPublishDelay, kPublishPeriod, publishIterations]() {
    std::this_thread::sleep_for(kPublishDelay);
    for (int i = 0; i < publishIterations; ++i) {
      publisher->publish(msg);
      std::this_thread::sleep_for(kPublishPeriod);
    }
  });

  const auto received = trajectoryClient.waitForOne_TrajP_map_robot(std::chrono::seconds(1));

  publisherThread.join();

  ASSERT_TRUE(received.has_value());
  EXPECT_EQ(received->parentFrameId_, kFrameMap);
  EXPECT_EQ(received->childFrameId_, kFrameRobot);
  EXPECT_NEAR(received->translation_.x(), static_cast<float>(kPositionX), 1e-6F);
  EXPECT_NEAR(received->translation_.y(), static_cast<float>(kPositionY), 1e-6F);
  EXPECT_NEAR(received->translation_.z(), static_cast<float>(kPositionZ), 1e-6F);
}

TEST_F(TrajectoryClientTest, SubscribeAndUnsubscribe_T_map_robotStopsCallback) {
  const std::string kNodeName{"trajectory_client_subscribe_unsubscribe_test"};
  const std::string kPublisherNodeName{"trajectory_client_subscribe_unsubscribe_publisher_test"};
  const std::string kFrameMap{"map"};
  constexpr double kFirstPositionX{2.0};
  constexpr double kSecondPositionX{9.0};
  const std::chrono::milliseconds kSpinSleep(20);
  const std::chrono::milliseconds kDeadline(1500);

  const auto topicName = findSlamTopic(SlamTopics::T_map_robot);
  ASSERT_TRUE(topicName.has_value());

  auto node = std::make_shared<rclcpp::Node>(kNodeName);
  auto publisherNode = std::make_shared<rclcpp::Node>(kPublisherNodeName);
  auto publisher = publisherNode->create_publisher<geometry_msgs::msg::PoseStamped>(topicName.value(), 10);
  TrajectoryClient trajectoryClient(node);

  std::atomic<int> callbackCount{0};
  std::atomic<float> lastX{0.0F};
  const auto subscribeResult = trajectoryClient.subscribe_T_map_robot([&callbackCount, &lastX](const TransformSe3& T_map_robot) {
    ++callbackCount;
    lastX.store(T_map_robot.translation_.x());
  });
  ASSERT_TRUE(subscribeResult);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.add_node(publisherNode);

  geometry_msgs::msg::PoseStamped firstMsg;
  firstMsg.header.frame_id = kFrameMap;
  firstMsg.pose.position.x = kFirstPositionX;
  firstMsg.pose.orientation.w = 1.0;

  const auto startTime = std::chrono::steady_clock::now();
  while (callbackCount.load() == 0 && std::chrono::steady_clock::now() - startTime < kDeadline) {
    publisher->publish(firstMsg);
    executor.spin_some();
    std::this_thread::sleep_for(kSpinSleep);
  }

  ASSERT_GT(callbackCount.load(), 0);
  EXPECT_NEAR(lastX.load(), static_cast<float>(kFirstPositionX), 1e-6F);

  const int callbackCountBeforeUnsubscribe = callbackCount.load();
  const auto unsubscribeResult = trajectoryClient.unsubscribe_T_map_robot();
  ASSERT_TRUE(unsubscribeResult);

  geometry_msgs::msg::PoseStamped secondMsg;
  secondMsg.header.frame_id = kFrameMap;
  secondMsg.pose.position.x = kSecondPositionX;
  secondMsg.pose.orientation.w = 1.0;

  for (int i = 0; i < 20; ++i) {
    publisher->publish(secondMsg);
    executor.spin_some();
    std::this_thread::sleep_for(kSpinSleep);
  }

  EXPECT_EQ(callbackCount.load(), callbackCountBeforeUnsubscribe);
}

TEST_F(TrajectoryClientTest, WaitForOne_geodesy_metadataReturnsDeserializedReferenceFrame) {
  const std::string kNodeName{"trajectory_client_wait_for_one_geodesy_metadata_test"};
  const std::string kPublisherNodeName{"trajectory_client_wait_for_one_geodesy_metadata_publisher_test"};
  const double kOriginLatitudeDeg{46.53172246723324};
  const double kOriginLongitudeDeg{6.60060139070338};
  const double kOriginAltitudeMeters{490.4927372752118};
  const std::chrono::milliseconds kPublishDelay(50);
  const std::chrono::milliseconds kPublishPeriod(30);
  int publishIterations = 8;

  const auto topicName = findTrajectoryFusionTopic(TrajectoryFusionTopics::geodesy_metadata);
  ASSERT_TRUE(topicName.has_value());

  auto node = std::make_shared<rclcpp::Node>(kNodeName);
  auto publisherNode = std::make_shared<rclcpp::Node>(kPublisherNodeName);
  auto publisher = publisherNode->create_publisher<geodetic_ros2_msgs::msg::GeodeticFrameMetadata>(topicName.value(), 10);
  TrajectoryClient trajectoryClient(node);

  geodetic_ros2_msgs::msg::GeodeticFrameMetadata msg;
  msg.t_lla_enu.latitude_deg = kOriginLatitudeDeg;
  msg.t_lla_enu.longitude_deg = kOriginLongitudeDeg;
  msg.t_lla_enu.altitude_m = kOriginAltitudeMeters;
  msg.crs = "EPSG:4979";
  msg.datum = "WGS84";
  msg.vertical_datum = "ellipsoidal";

  std::thread publisherThread([publisher, msg, kPublishDelay, kPublishPeriod, publishIterations]() {
    std::this_thread::sleep_for(kPublishDelay);
    for (int i = 0; i < publishIterations; ++i) {
      publisher->publish(msg);
      std::this_thread::sleep_for(kPublishPeriod);
    }
  });

  const auto received = trajectoryClient.waitForOne_geodesy_metadata(std::chrono::seconds(1));

  publisherThread.join();

  ASSERT_TRUE(received.has_value());
  EXPECT_DOUBLE_EQ(received->T_lla_enu_.latitudeDeg_, kOriginLatitudeDeg);
  EXPECT_DOUBLE_EQ(received->T_lla_enu_.longitudeDeg_, kOriginLongitudeDeg);
  EXPECT_DOUBLE_EQ(received->T_lla_enu_.altitudeMeters_, kOriginAltitudeMeters);
  EXPECT_EQ(received->crs_, "EPSG:4979");
  EXPECT_EQ(received->datum_, "WGS84");
  EXPECT_EQ(received->verticalDatum_, "ellipsoidal");
}

TEST_F(TrajectoryClientTest, SubscribeAndUnsubscribe_geodesy_metadataStopsCallback) {
  const std::string kNodeName{"trajectory_client_subscribe_unsubscribe_geodesy_metadata_test"};
  const std::string kPublisherNodeName{"trajectory_client_subscribe_unsubscribe_geodesy_metadata_publisher_test"};
  const double kFirstOriginLatitudeDeg{46.53172246723324};
  const double kSecondOriginLatitudeDeg{46.93172246723324};
  const std::chrono::milliseconds kSpinSleep(20);
  const std::chrono::milliseconds kDeadline(1500);

  const auto topicName = findTrajectoryFusionTopic(TrajectoryFusionTopics::geodesy_metadata);
  ASSERT_TRUE(topicName.has_value());

  auto node = std::make_shared<rclcpp::Node>(kNodeName);
  auto publisherNode = std::make_shared<rclcpp::Node>(kPublisherNodeName);
  auto publisher = publisherNode->create_publisher<geodetic_ros2_msgs::msg::GeodeticFrameMetadata>(topicName.value(), 10);
  TrajectoryClient trajectoryClient(node);

  std::atomic<int> callbackCount{0};
  std::atomic<double> lastLatitudeDeg{0.0};
  const auto subscribeResult = trajectoryClient.subscribe_geodesy_metadata(
      [&callbackCount, &lastLatitudeDeg](const spatial_atlas::sensors::GeodeticFrameMetadata& frame) {
        ++callbackCount;
        lastLatitudeDeg.store(frame.T_lla_enu_.latitudeDeg_);
      });
  ASSERT_TRUE(subscribeResult);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.add_node(publisherNode);

  geodetic_ros2_msgs::msg::GeodeticFrameMetadata firstMsg;
  firstMsg.t_lla_enu.latitude_deg = kFirstOriginLatitudeDeg;
  firstMsg.t_lla_enu.longitude_deg = 6.60060139070338;
  firstMsg.t_lla_enu.altitude_m = 490.4927372752118;
  firstMsg.crs = "EPSG:4979";
  firstMsg.datum = "WGS84";
  firstMsg.vertical_datum = "ellipsoidal";

  const auto startTime = std::chrono::steady_clock::now();
  while (callbackCount.load() == 0 && std::chrono::steady_clock::now() - startTime < kDeadline) {
    publisher->publish(firstMsg);
    executor.spin_some();
    std::this_thread::sleep_for(kSpinSleep);
  }

  ASSERT_GT(callbackCount.load(), 0);
  EXPECT_DOUBLE_EQ(lastLatitudeDeg.load(), kFirstOriginLatitudeDeg);

  const int callbackCountBeforeUnsubscribe = callbackCount.load();
  const auto unsubscribeResult = trajectoryClient.unsubscribe_geodesy_metadata();
  ASSERT_TRUE(unsubscribeResult);

  geodetic_ros2_msgs::msg::GeodeticFrameMetadata secondMsg;
  secondMsg.t_lla_enu.latitude_deg = kSecondOriginLatitudeDeg;
  secondMsg.t_lla_enu.longitude_deg = 6.60060139070338;
  secondMsg.t_lla_enu.altitude_m = 490.4927372752118;
  secondMsg.crs = "EPSG:4979";
  secondMsg.datum = "WGS84";
  secondMsg.vertical_datum = "ellipsoidal";

  for (int i = 0; i < 20; ++i) {
    publisher->publish(secondMsg);
    executor.spin_some();
    std::this_thread::sleep_for(kSpinSleep);
  }

  EXPECT_EQ(callbackCount.load(), callbackCountBeforeUnsubscribe);
}

}  // namespace spatial_atlas::wayfinder_api
