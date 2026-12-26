#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>

#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>

#include <slam/data_structures/typedefs.hpp>
#include <slam/enumerations/OperationMode.hpp>
#include <slam_ros2_msgs/msg/initial_guess_method.hpp>
#include <slam_ros2_msgs/srv/workflow_relocalize.hpp>

#include "wayfinder_api/ServiceRegistry.hpp"
#include "wayfinder_api/WorkflowClient.hpp"

namespace spatial_atlas::wayfinder_api {

class WorkflowClientTest : public ::testing::Test {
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

TEST_F(WorkflowClientTest, ManualPoseOptionsSendPoseAndSelectManualPoseMethod) {
  const std::string kClientNodeName{"workflow_client_manual_pose_test"};
  const std::string kServerNodeName{"workflow_client_manual_pose_server_test"};
  const std::string kMapFrame{"map"};
  const std::string kRobotFrame{"robot"};
  const slam::Vector3 kTranslation{1.0F, -2.0F, 0.5F};
  const slam::Quaternion kRotation{slam::AngleAxis(0.25F, slam::Vector3::UnitZ())};
  const auto kOperationMode = slam::OperationMode::kLocalizationAndMapping;

  const auto serviceName = findOrchestratorService(OrchestratorServices::workflow_relocalize_in_prior_map);
  ASSERT_TRUE(serviceName.has_value());

  auto clientNode = std::make_shared<rclcpp::Node>(kClientNodeName);
  auto serverNode = std::make_shared<rclcpp::Node>(kServerNodeName);
  std::mutex requestMutex;
  std::optional<slam_ros2_msgs::srv::WorkflowRelocalize::Request> receivedRequest;
  auto service = serverNode->create_service<slam_ros2_msgs::srv::WorkflowRelocalize>(
      serviceName.value(),
      [&requestMutex, &receivedRequest](const std::shared_ptr<slam_ros2_msgs::srv::WorkflowRelocalize::Request> request,
                                       std::shared_ptr<slam_ros2_msgs::srv::WorkflowRelocalize::Response> response) {
        {
          std::lock_guard<std::mutex> lock(requestMutex);
          receivedRequest = *request;
        }
        response->success = true;
        response->message = "Relocalized.";
      });

  rclcpp::executors::SingleThreadedExecutor serverExecutor;
  serverExecutor.add_node(serverNode);
  std::thread serverThread([&serverExecutor]() { serverExecutor.spin(); });

  WorkflowClient client(clientNode);
  const slam::TransformSe3 manualInitialGuess_T_map_robot{kMapFrame, kRobotFrame, kTranslation, kRotation};
  const bool success = client.spinWorkflowRelocalize(
      RelocalizationOptions{ManualInitialGuess{.T_map_robot_ = manualInitialGuess_T_map_robot}, kOperationMode},
      std::chrono::seconds(2), std::chrono::seconds(2));

  serverExecutor.cancel();
  serverThread.join();

  ASSERT_TRUE(success);
  std::lock_guard<std::mutex> lock(requestMutex);
  ASSERT_TRUE(receivedRequest.has_value());
  EXPECT_EQ(receivedRequest->initial_guess_method.value, slam_ros2_msgs::msg::InitialGuessMethod::MANUAL_POSE);
  EXPECT_EQ(receivedRequest->manual_initial_guess.header.frame_id, kMapFrame);
  EXPECT_NEAR(receivedRequest->manual_initial_guess.pose.position.x, static_cast<double>(kTranslation.x()), 1e-6);
  EXPECT_NEAR(receivedRequest->manual_initial_guess.pose.position.y, static_cast<double>(kTranslation.y()), 1e-6);
  EXPECT_NEAR(receivedRequest->manual_initial_guess.pose.position.z, static_cast<double>(kTranslation.z()), 1e-6);
  EXPECT_NEAR(receivedRequest->manual_initial_guess.pose.orientation.z, static_cast<double>(kRotation.z()), 1e-6);
  EXPECT_NEAR(receivedRequest->manual_initial_guess.pose.orientation.w, static_cast<double>(kRotation.w()), 1e-6);
}

}  // namespace spatial_atlas::wayfinder_api
