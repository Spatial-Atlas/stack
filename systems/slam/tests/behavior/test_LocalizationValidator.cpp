#include <gtest/gtest.h>

#include "slam/behavior/LocalizationValidator.hpp"
#include "slam/enumerations/LocalizationQuality.hpp"

namespace spatial_atlas::slam::behavior {

TrajPoint buildTrajPoint(const Vector3& translation, const Quaternion& rotation, const Vector3& linearVelocity) {
  const TimePoint kStamp{};
  return {kStamp, "map", "base", translation, rotation, linearVelocity};
}

TEST(LocalizationValidatorTest, AssessQualityReturnsOkForSmallResiduals) {
  const LocalizationValidator::Parameters parameters{};
  LocalizationValidator validator;
  validator.configure(parameters);

  const TrajPoint prev_TrajP_map_robot = buildTrajPoint(Vector3::Zero(), Quaternion::Identity(), Vector3::Zero());
  const TrajPoint propagated_TrajP_map_robot = buildTrajPoint(Vector3(0.1F, 0.0F, 0.0F), Quaternion::Identity(), Vector3(0.1F, 0.0F, 0.0F));
  const TrajPoint registered_TrajP_map_robot = buildTrajPoint(Vector3(0.2F, 0.0F, 0.0F), Quaternion::Identity(), Vector3(0.2F, 0.0F, 0.0F));

  EXPECT_EQ(validator.assessQuality(prev_TrajP_map_robot, propagated_TrajP_map_robot, registered_TrajP_map_robot),
            LocalizationQuality::kOk);
}

TEST(LocalizationValidatorTest, AssessQualityReturnsDegradedSmallJumpForTranslationDelta) {
  LocalizationValidator::Parameters parameters{};
  parameters.maxTranslationDeltaToPreviousMeters_ = 0.5F;
  LocalizationValidator validator;
  validator.configure(parameters);

  const TrajPoint prev_TrajP_map_robot = buildTrajPoint(Vector3::Zero(), Quaternion::Identity(), Vector3::Zero());
  const TrajPoint propagated_TrajP_map_robot = buildTrajPoint(Vector3::Zero(), Quaternion::Identity(), Vector3::Zero());
  const TrajPoint registered_TrajP_map_robot = buildTrajPoint(Vector3(2.0F, 0.0F, 0.0F), Quaternion::Identity(), Vector3::Zero());

  EXPECT_EQ(validator.assessQuality(prev_TrajP_map_robot, propagated_TrajP_map_robot, registered_TrajP_map_robot),
            LocalizationQuality::kDegradedSmallJump);
}

TEST(LocalizationValidatorTest, AssessQualityReturnsFailLargeVelocityForVelocityResidual) {
  LocalizationValidator::Parameters parameters{};
  parameters.maxVelocityResidualToPriorMetersPerSecond_ = 0.1F;
  LocalizationValidator validator;
  validator.configure(parameters);

  const TrajPoint prev_TrajP_map_robot = buildTrajPoint(Vector3::Zero(), Quaternion::Identity(), Vector3::Zero());
  const TrajPoint propagated_TrajP_map_robot = buildTrajPoint(Vector3::Zero(), Quaternion::Identity(), Vector3(0.0F, 0.0F, 0.0F));
  const TrajPoint registered_TrajP_map_robot = buildTrajPoint(Vector3::Zero(), Quaternion::Identity(), Vector3(1.0F, 0.0F, 0.0F));

  EXPECT_EQ(validator.assessQuality(prev_TrajP_map_robot, propagated_TrajP_map_robot, registered_TrajP_map_robot),
            LocalizationQuality::kRejectedLargeVelocity);
}

TEST(LocalizationValidatorTest, AssessQualityReturnsFailLargeJumpForOrientationResidual) {
  LocalizationValidator::Parameters parameters{};
  parameters.maxOrientationResidualToPriorRad_ = 0.1F;
  LocalizationValidator validator;
  validator.configure(parameters);

  const TrajPoint prev_TrajP_map_robot = buildTrajPoint(Vector3::Zero(), Quaternion::Identity(), Vector3::Zero());
  const TrajPoint propagated_TrajP_map_robot = buildTrajPoint(Vector3::Zero(), Quaternion::Identity(), Vector3::Zero());
  const Quaternion kCorrectedRotation{AngleAxis(0.5F, Vector3::UnitZ())};
  const TrajPoint registered_TrajP_map_robot = buildTrajPoint(Vector3::Zero(), kCorrectedRotation, Vector3::Zero());

  EXPECT_EQ(validator.assessQuality(prev_TrajP_map_robot, propagated_TrajP_map_robot, registered_TrajP_map_robot),
            LocalizationQuality::kRejectedLargeJump);
}

}  // namespace spatial_atlas::slam::behavior
