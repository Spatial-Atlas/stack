#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <file_handling_ros2_msgs/msg/file_error_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <slam/kinematics/CoordinateFramesManager.hpp>

#include <file_handling_ros2_msgs/srv/load_file.hpp>
#include <file_handling_ros2_msgs/srv/save_file.hpp>

#include "slam_ros2/DenseMappingNode.hpp"

namespace spatial_atlas::slam::ros2 {

std::string makeUniqueName(const std::string& prefix) {
  static std::atomic_uint64_t counter{0U};
  return prefix + "_" + std::to_string(counter.fetch_add(1U));
}

std::filesystem::path makeTemporaryPath(const std::string& stem, const std::string& extension) {
  static std::atomic_uint64_t counter{0U};
  return std::filesystem::temp_directory_path() / (stem + "_" + std::to_string(counter.fetch_add(1U)) + extension);
}

void writeStringToFile(const std::filesystem::path& path, const std::string& contents) {
  std::ofstream outputFile(path, std::ios::out | std::ios::trunc);
  ASSERT_TRUE(outputFile.is_open());
  outputFile << contents;
  outputFile.close();
}

std::filesystem::path writeTransformsYamlFile() {
  const std::filesystem::path yamlPath{makeTemporaryPath("dense_mapping_transforms", ".yaml")};
  const std::string yamlContents{
      "transforms:\n"
      "  T_base_lidar:\n"
      "    rotation: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]\n"
      "    translation: [0.0, 0.0, 0.0]\n"
      "  T_base_imu:\n"
      "    rotation: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]\n"
      "    translation: [0.0, 0.0, 0.0]\n"};
  writeStringToFile(yamlPath, yamlContents);
  return yamlPath;
}

std::filesystem::path writeAsciiPlyGridFile(const bool includeNormals) {
  const std::filesystem::path plyPath{
      makeTemporaryPath(includeNormals ? "dense_mapping_grid_normals" : "dense_mapping_grid_no_normals", ".ply")};
  std::ofstream outputFile(plyPath, std::ios::out | std::ios::trunc);
  EXPECT_TRUE(outputFile.is_open());
  outputFile << "ply\n";
  outputFile << "format ascii 1.0\n";
  outputFile << "element vertex 16\n";
  outputFile << "property float x\n";
  outputFile << "property float y\n";
  outputFile << "property float z\n";
  if (includeNormals) {
    outputFile << "property float nx\n";
    outputFile << "property float ny\n";
    outputFile << "property float nz\n";
  }
  outputFile << "end_header\n";
  for (int x = 0; x < 4; ++x) {
    for (int y = 0; y < 4; ++y) {
      outputFile << static_cast<float>(x) << " " << static_cast<float>(y) << " 0";
      if (includeNormals) {
        outputFile << " 0 0 1";
      }
      outputFile << "\n";
    }
  }
  outputFile.close();
  return plyPath;
}

std::vector<rclcpp::Parameter> makeBaseParameterOverrides(const std::filesystem::path& transformsPath) {
  return {
      rclcpp::Parameter("coordinate_frames.provider_backend", "yaml"),
      rclcpp::Parameter("coordinate_frames.transforms_file", transformsPath.string()),
      rclcpp::Parameter("coordinate_frames.robot.imu", "imu"),
      rclcpp::Parameter("coordinate_frames.robot.lidar", "lidar"),
      rclcpp::Parameter("coordinate_frames.robot.base", "base"),
      rclcpp::Parameter("coordinate_frames.robot.estimation", "base"),
      rclcpp::Parameter("coordinate_frames.inertial.odometry", "odom"),
      rclcpp::Parameter("coordinate_frames.inertial.map", "map"),
      rclcpp::Parameter("input_point_cloud_topic", "/sensor/point_cloud"),
      rclcpp::Parameter("publish_period_s", 0.01),
      rclcpp::Parameter("normal_estimation_knn", 16),
      rclcpp::Parameter("normal_estimation_max_radius_m", 10.0),
  };
}

class DenseMappingNodeTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    int argc = 0;
    rclcpp::init(argc, nullptr);
  }

  static void TearDownTestSuite() {
    rclcpp::shutdown();
  }

  void SetUp() override {
    slam::CoordinateFramesManager::instance().clear();
    ioNode_ = std::make_shared<rclcpp::Node>(makeUniqueName("dense_mapping_io"));
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(ioNode_);
  }

  void TearDown() override {
    slam::CoordinateFramesManager::instance().clear();
  }

  std::shared_ptr<DenseMappingNode> createDenseMappingNode(const std::vector<rclcpp::Parameter>& overrides) {
    rclcpp::NodeOptions options;
    options.parameter_overrides(overrides);
    auto node = std::make_shared<DenseMappingNode>(makeUniqueName("dense_mapper_test"), options);
    EXPECT_TRUE(node->readParameters());
    node->initTransport();
    executor_->add_node(node);
    return node;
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

  std::optional<file_handling_ros2_msgs::srv::LoadFile::Response> callImportMapFromFileService(const std::string& filePath) {
    auto client = ioNode_->create_client<file_handling_ros2_msgs::srv::LoadFile>("/dense_mapper/import_map_from_file");
    const bool serviceAvailable = spinExecutorUntil([&]() { return client->service_is_ready(); }, std::chrono::milliseconds(2000));
    if (!serviceAvailable) {
      return std::nullopt;
    }

    auto request = std::make_shared<file_handling_ros2_msgs::srv::LoadFile::Request>();
    request->file_path = filePath;

    auto future = client->async_send_request(request);
    const bool requestCompleted = spinExecutorUntil(
        [&]() { return future.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready; }, std::chrono::milliseconds(2000));
    if (!requestCompleted) {
      return std::nullopt;
    }

    return *future.get();
  }

  std::optional<file_handling_ros2_msgs::srv::SaveFile::Response> callSaveMapToFileService(const std::string& filePath) {
    auto client = ioNode_->create_client<file_handling_ros2_msgs::srv::SaveFile>("/dense_mapper/export_map_to_file");
    const bool serviceAvailable = spinExecutorUntil([&]() { return client->service_is_ready(); }, std::chrono::milliseconds(2000));
    if (!serviceAvailable) {
      return std::nullopt;
    }

    auto request = std::make_shared<file_handling_ros2_msgs::srv::SaveFile::Request>();
    request->file_path = filePath;

    auto future = client->async_send_request(request);
    const bool requestCompleted = spinExecutorUntil(
        [&]() { return future.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready; }, std::chrono::milliseconds(2000));
    if (!requestCompleted) {
      return std::nullopt;
    }

    return *future.get();
  }

  std::shared_ptr<rclcpp::Node> ioNode_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
};

TEST_F(DenseMappingNodeTest, ReadParametersSucceedsWithProvidedOverrides) {
  const std::filesystem::path transformsPath{writeTransformsYamlFile()};
  const auto baseOverrides{makeBaseParameterOverrides(transformsPath)};

  rclcpp::NodeOptions options;
  options.parameter_overrides(baseOverrides);
  auto node = std::make_shared<DenseMappingNode>(makeUniqueName("dense_mapper_read_parameters"), options);
  EXPECT_TRUE(node->readParameters());
}

TEST_F(DenseMappingNodeTest, ImportMapFromFileServiceAlwaysReestimatesNormalsAndPublishesNormals) {
  const std::filesystem::path transformsPath{writeTransformsYamlFile()};
  auto denseMapperNode = createDenseMappingNode(makeBaseParameterOverrides(transformsPath));
  ASSERT_NE(denseMapperNode, nullptr);

  sensor_msgs::msg::PointCloud2 lastMapPointCloud;
  bool mapPointCloudReceived{false};
  rclcpp::QoS latchedQos(1);
  latchedQos.best_effort();
  latchedQos.transient_local();
  auto mapSubscriber = ioNode_->create_subscription<sensor_msgs::msg::PointCloud2>("/dense_mapper/map_point_cloud", latchedQos,
                                                                                   [&](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
                                                                                     lastMapPointCloud = *msg;
                                                                                     mapPointCloudReceived = true;
                                                                                   });
  ASSERT_NE(mapSubscriber, nullptr);

  // Case 1: Normals are available in the file.
  const std::filesystem::path plyWithNormalsPath{writeAsciiPlyGridFile(true)};
  const auto responseWithNormals = callImportMapFromFileService(plyWithNormalsPath.string());
  ASSERT_TRUE(responseWithNormals.has_value());
  EXPECT_TRUE(responseWithNormals->success);
  EXPECT_EQ(responseWithNormals->file_error.code, file_handling_ros2_msgs::msg::FileErrorDescriptor::OK);
  EXPECT_FALSE(responseWithNormals->message.empty());

  // Case 2: No normals in file. Normals are still re-estimated.
  const std::filesystem::path plyWithoutNormalsPath{writeAsciiPlyGridFile(false)};
  const auto responseWithoutNormals = callImportMapFromFileService(plyWithoutNormalsPath.string());
  ASSERT_TRUE(responseWithoutNormals.has_value());
  EXPECT_TRUE(responseWithoutNormals->success);
  EXPECT_EQ(responseWithoutNormals->file_error.code, file_handling_ros2_msgs::msg::FileErrorDescriptor::OK);
  EXPECT_FALSE(responseWithoutNormals->message.empty());

  const bool didReceiveMapPointCloudAfterLoad{spinExecutorUntil([&]() { return mapPointCloudReceived; }, std::chrono::milliseconds(2000))};
  ASSERT_TRUE(didReceiveMapPointCloudAfterLoad);

  const auto hasFieldNamed = [&](const std::string& fieldName) {
    return std::any_of(lastMapPointCloud.fields.begin(), lastMapPointCloud.fields.end(),
                       [&](const auto& field) { return field.name == fieldName; });
  };
  EXPECT_TRUE(hasFieldNamed("normal_x"));
  EXPECT_TRUE(hasFieldNamed("normal_y"));
  EXPECT_TRUE(hasFieldNamed("normal_z"));
}

TEST_F(DenseMappingNodeTest, ImportMapFromFileServiceFailsForMissingFile) {
  const std::filesystem::path transformsPath{writeTransformsYamlFile()};
  auto denseMapperNode = createDenseMappingNode(makeBaseParameterOverrides(transformsPath));
  ASSERT_NE(denseMapperNode, nullptr);

  const auto response = callImportMapFromFileService("/tmp/this_file_does_not_exist_1234567890.ply");
  ASSERT_TRUE(response.has_value());
  EXPECT_FALSE(response->success);
  EXPECT_EQ(response->file_error.code, file_handling_ros2_msgs::msg::FileErrorDescriptor::FILE_NOT_FOUND);
  EXPECT_FALSE(response->file_error.details.empty());
}

TEST_F(DenseMappingNodeTest, ImportMapFromFileServiceFailsForEmptyPathAndUnsupportedExtension) {
  const std::filesystem::path transformsPath{writeTransformsYamlFile()};
  auto denseMapperNode = createDenseMappingNode(makeBaseParameterOverrides(transformsPath));
  ASSERT_NE(denseMapperNode, nullptr);

  const auto emptyPathResponse = callImportMapFromFileService("");
  ASSERT_TRUE(emptyPathResponse.has_value());
  EXPECT_FALSE(emptyPathResponse->success);
  EXPECT_EQ(emptyPathResponse->file_error.code, file_handling_ros2_msgs::msg::FileErrorDescriptor::INVALID_REQUEST);

  const std::filesystem::path wrongExtensionPath{makeTemporaryPath("dense_mapping_wrong_extension", ".txt")};
  writeStringToFile(wrongExtensionPath, "not a ply file");
  const auto wrongExtensionResponse = callImportMapFromFileService(wrongExtensionPath.string());
  ASSERT_TRUE(wrongExtensionResponse.has_value());
  EXPECT_FALSE(wrongExtensionResponse->success);
  EXPECT_EQ(wrongExtensionResponse->file_error.code, file_handling_ros2_msgs::msg::FileErrorDescriptor::UNSUPPORTED_EXTENSION);
}

TEST_F(DenseMappingNodeTest, SaveMapToFileServiceExportsPlyAndCanBeReloaded) {
  const std::filesystem::path transformsPath{writeTransformsYamlFile()};
  auto denseMapperNode = createDenseMappingNode(makeBaseParameterOverrides(transformsPath));
  ASSERT_NE(denseMapperNode, nullptr);

  const std::filesystem::path sourcePlyPath{writeAsciiPlyGridFile(true)};
  const auto loadResponse = callImportMapFromFileService(sourcePlyPath.string());
  ASSERT_TRUE(loadResponse.has_value());
  ASSERT_TRUE(loadResponse->success);

  const std::filesystem::path outputPlyPath{makeTemporaryPath("dense_mapping_export", ".ply")};
  const auto saveResponse = callSaveMapToFileService(outputPlyPath.string());
  ASSERT_TRUE(saveResponse.has_value());
  EXPECT_TRUE(saveResponse->success);
  EXPECT_EQ(saveResponse->file_error.code, file_handling_ros2_msgs::msg::FileErrorDescriptor::OK);
  EXPECT_TRUE(std::filesystem::exists(outputPlyPath));
  EXPECT_GT(std::filesystem::file_size(outputPlyPath), 0U);

  const auto reloadResponse = callImportMapFromFileService(outputPlyPath.string());
  ASSERT_TRUE(reloadResponse.has_value());
  EXPECT_TRUE(reloadResponse->success);
  EXPECT_EQ(reloadResponse->file_error.code, file_handling_ros2_msgs::msg::FileErrorDescriptor::OK);
}

}  // namespace spatial_atlas::slam::ros2
