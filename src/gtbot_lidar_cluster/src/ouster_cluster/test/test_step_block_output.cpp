#include <gtest/gtest.h>
#include "ouster_cluster/step_block_output.hpp"

TEST(StepBlockOutput, PosePointCovarianceRoundTripAndInactiveIdentity)
{
  ouster_cluster::ImuLevel level; level.valid = true; level.roll = .23; level.pitch = -.17;
  const Eigen::Matrix3d r = (Eigen::AngleAxisd(level.pitch, Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(level.roll, Eigen::Vector3d::UnitX())).toRotationMatrix();
  const Eigen::Vector3d original(2, -.4, .7), leveled = r * original;
  const Eigen::Quaterniond orientation(Eigen::AngleAxisd(.6, Eigen::Vector3d(1, 2, 3).normalized()));
  const Eigen::Quaterniond aligned = Eigen::Quaterniond(r) * orientation;
  geometry_msgs::msg::Pose pose;
  pose.position.x = leveled.x(); pose.position.y = leveled.y(); pose.position.z = leveled.z();
  pose.orientation.x = aligned.x(); pose.orientation.y = aligned.y();
  pose.orientation.z = aligned.z(); pose.orientation.w = aligned.w();
  auto point = pose.position;
  Eigen::Matrix<double, 6, 6> a;
  for (int i = 0; i < 6; ++i) {for (int j = 0; j < 6; ++j) {a(i, j) = std::sin(i * 6 + j + 1);}}
  const Eigen::Matrix<double, 6, 6> original_cov = a * a.transpose();
  Eigen::Matrix<double, 6, 6> rotation = Eigen::Matrix<double, 6, 6>::Zero();
  rotation.topLeftCorner<3, 3>() = r; rotation.bottomRightCorner<3, 3>() = r;
  std::array<double, 36> covariance;
  Eigen::Map<Eigen::Matrix<double, 6, 6, Eigen::RowMajor>> c(covariance.data());
  c = rotation * original_cov * rotation.transpose();
  const ouster_cluster::StepBlockOutput output(level, true);
  output.pose(pose); output.point(point); output.covariance(covariance);
  EXPECT_LT((Eigen::Vector3d(point.x, point.y, point.z) - original).norm(), 1e-9);
  EXPECT_EQ(point, pose.position);
  EXPECT_LT(Eigen::Quaterniond(pose.orientation.w, pose.orientation.x, pose.orientation.y,
    pose.orientation.z).angularDistance(orientation), 1e-9);
  EXPECT_LT((c - original_cov).norm(), 1e-9);
  const auto saved_pose = pose; const auto saved_point = point; const auto saved_cov = covariance;
  for (bool valid : {false, true}) {
    level.valid = valid;
    const ouster_cluster::StepBlockOutput inactive(level, !valid);
    inactive.pose(pose); inactive.point(point); inactive.covariance(covariance);
    EXPECT_EQ(pose, saved_pose); EXPECT_EQ(point, saved_point); EXPECT_EQ(covariance, saved_cov);
  }
}
