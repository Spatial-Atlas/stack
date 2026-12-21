// NOLINTBEGIN(cppcoreguidelines-avoid-magic-numbers, readability-magic-numbers)

#include <gtest/gtest.h>

#include <yaml-cpp/yaml.h>

#include "kinematics_cpp/TransformSe3.hpp"
#include "kinematics_cpp/yaml_parsing.hpp"

extern template struct spatial_atlas::kinematics::TransformSe3T<float>;
using TransformSe3f = spatial_atlas::kinematics::TransformSe3T<float>;

TEST(YamlParsingTest, LoadTranslationFromYamlParsesValidVector) {
  const YAML::Node translation{YAML::Load("[1.0, -2.5, 3.25]")};

  const auto parsed = spatial_atlas::kinematics::loadTranslationFromYaml<float>(translation, "T_base_imu");

  EXPECT_FLOAT_EQ(parsed.x(), 1.0F);
  EXPECT_FLOAT_EQ(parsed.y(), -2.5F);
  EXPECT_FLOAT_EQ(parsed.z(), 3.25F);
}

TEST(YamlParsingTest, LoadTranslationFromYamlThrowsOnInvalidShape) {
  const YAML::Node translation{YAML::Load("[1.0, 2.0]")};

  EXPECT_THROW(spatial_atlas::kinematics::loadTranslationFromYaml<float>(translation, "T_base_imu"), std::invalid_argument);
}

TEST(YamlParsingTest, LoadRotationMatrixFromYamlParsesValidMatrix) {
  const YAML::Node rotation{YAML::Load(
      R"(
      [
        [1.0, 0.0, 0.0],
        [0.0, 0.0, -1.0],
        [0.0, 1.0, 0.0]
      ]
      )")};

  const auto parsed = spatial_atlas::kinematics::loadRotationMatrixFromYaml<float>(rotation, "T_base_imu");

  EXPECT_FLOAT_EQ(parsed(0, 0), 1.0F);
  EXPECT_FLOAT_EQ(parsed(0, 1), 0.0F);
  EXPECT_FLOAT_EQ(parsed(0, 2), 0.0F);
  EXPECT_FLOAT_EQ(parsed(1, 0), 0.0F);
  EXPECT_FLOAT_EQ(parsed(1, 1), 0.0F);
  EXPECT_FLOAT_EQ(parsed(1, 2), -1.0F);
  EXPECT_FLOAT_EQ(parsed(2, 0), 0.0F);
  EXPECT_FLOAT_EQ(parsed(2, 1), 1.0F);
  EXPECT_FLOAT_EQ(parsed(2, 2), 0.0F);
}

TEST(YamlParsingTest, LoadRotationMatrixFromYamlParsesValidFlatArray) {
  const YAML::Node rotation{YAML::Load("[1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 1.0, 0.0]")};

  const auto parsed = spatial_atlas::kinematics::loadRotationMatrixFromYaml<float>(rotation, "T_base_imu");

  EXPECT_FLOAT_EQ(parsed(0, 0), 1.0F);
  EXPECT_FLOAT_EQ(parsed(0, 1), 0.0F);
  EXPECT_FLOAT_EQ(parsed(0, 2), 0.0F);
  EXPECT_FLOAT_EQ(parsed(1, 0), 0.0F);
  EXPECT_FLOAT_EQ(parsed(1, 1), 0.0F);
  EXPECT_FLOAT_EQ(parsed(1, 2), -1.0F);
  EXPECT_FLOAT_EQ(parsed(2, 0), 0.0F);
  EXPECT_FLOAT_EQ(parsed(2, 1), 1.0F);
  EXPECT_FLOAT_EQ(parsed(2, 2), 0.0F);
}

TEST(YamlParsingTest, LoadRotationMatrixFromYamlThrowsOnInvalidShape) {
  const YAML::Node rotation{YAML::Load(
      R"(
      [
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0]
      ]
      )")};

  EXPECT_THROW(spatial_atlas::kinematics::loadRotationMatrixFromYaml<float>(rotation, "T_base_imu"), std::invalid_argument);
}

TEST(YamlParsingTest, LoadTransformSe3FromYamlParsesValidTransform) {
  const YAML::Node transformNode{YAML::Load(
      R"(
      rotation:
        [
          [1.0, 0.0, 0.0],
          [0.0, 1.0, 0.0],
          [0.0, 0.0, 1.0]
        ]
      translation: [0.1, -0.2, 0.3]
      )")};

  const TransformSe3f transform = spatial_atlas::kinematics::loadTransformSe3FromYaml<float>(transformNode, "base", "imu", "T_base_imu");

  EXPECT_EQ(transform.parentFrameId_, "base");
  EXPECT_EQ(transform.childFrameId_, "imu");
  EXPECT_FLOAT_EQ(transform.translation_.x(), 0.1F);
  EXPECT_FLOAT_EQ(transform.translation_.y(), -0.2F);
  EXPECT_FLOAT_EQ(transform.translation_.z(), 0.3F);
  EXPECT_TRUE(transform.rotation_.toRotationMatrix().isApprox(TransformSe3f::RotationMatrix::Identity()));
}

TEST(YamlParsingTest, LoadTransformSe3FromYamlParsesValidTransformWithFlatRotation) {
  const YAML::Node transformNode{YAML::Load(
      R"(
      rotation: [1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 1.0, 0.0]
      translation: [0.1, -0.2, 0.3]
      )")};

  const TransformSe3f transform = spatial_atlas::kinematics::loadTransformSe3FromYaml<float>(transformNode, "base", "imu", "T_base_imu");

  const TransformSe3f::RotationMatrix expectedRotation{
      (TransformSe3f::RotationMatrix{} << 1.0F, 0.0F, 0.0F, 0.0F, 0.0F, -1.0F, 0.0F, 1.0F, 0.0F).finished()};

  EXPECT_EQ(transform.parentFrameId_, "base");
  EXPECT_EQ(transform.childFrameId_, "imu");
  EXPECT_FLOAT_EQ(transform.translation_.x(), 0.1F);
  EXPECT_FLOAT_EQ(transform.translation_.y(), -0.2F);
  EXPECT_FLOAT_EQ(transform.translation_.z(), 0.3F);
  EXPECT_TRUE(transform.rotation_.toRotationMatrix().isApprox(expectedRotation));
}

TEST(YamlParsingTest, LoadTransformSe3FromYamlThrowsWhenRotationIsMissing) {
  const YAML::Node transformNode{YAML::Load(
      R"(
      translation: [0.0, 0.0, 0.0]
      )")};

  EXPECT_THROW(spatial_atlas::kinematics::loadTransformSe3FromYaml<float>(transformNode, "base", "imu", "T_base_imu"),
               std::invalid_argument);
}

TEST(YamlParsingTest, LoadTransformSe3FromYamlThrowsWhenTranslationIsMissing) {
  const YAML::Node transformNode{YAML::Load(
      R"(
      rotation:
        [
          [1.0, 0.0, 0.0],
          [0.0, 1.0, 0.0],
          [0.0, 0.0, 1.0]
        ]
      )")};

  EXPECT_THROW(spatial_atlas::kinematics::loadTransformSe3FromYaml<float>(transformNode, "base", "imu", "T_base_imu"),
               std::invalid_argument);
}

// NOLINTEND(cppcoreguidelines-avoid-magic-numbers, readability-magic-numbers)
