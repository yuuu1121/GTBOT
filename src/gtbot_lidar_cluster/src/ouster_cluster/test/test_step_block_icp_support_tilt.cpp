#include <gtest/gtest.h>
#include <random>
#include "ouster_cluster/step_block_icp.hpp"

namespace
{
namespace oc = ouster_cluster;
namespace si = oc::step_icp;
const oc::TriMesh mesh = oc::loadBinaryStl(STEP_BLOCK_MODEL);
const auto faces = oc::selectFitFaces(mesh);
constexpr double rad = M_PI / 180;
struct Scene {oc::OrganizedCloud cloud; oc::StepBlockResult detection; si::Vec5 truth; double z = -0.40;};
Scene sample(double range, double yaw, double noise = 0, int seed = 1,
  double roll = 0, double pitch = 0, bool edge_pixels = true, bool /*quantized*/ = false, double lateral = 0)
{
  Scene s; s.truth << range, lateral, roll, pitch, yaw;
  const si::Pose pose(s.truth, s.z);
  std::mt19937 rng(seed); std::normal_distribution<double> gaussian(0, noise);
  const double offset = oc::StepBlockIcpParams{}.beam_origin_offset;
  std::uniform_real_distribution<double> phase_distribution(0, 1);
  const double phase = phase_distribution(rng);
  auto & cloud = s.cloud; cloud.width = 1024; cloud.height = 128;
  const int size = cloud.width * cloud.height;
  cloud.x.resize(size); cloud.y.resize(size); cloud.z.resize(size);
  cloud.valid.resize(size); cloud.range.resize(size); cloud.refl.resize(size);
  // Organized OS0 grid with a uniform sub-column phase: edges lie between rays.
  for (int ring = 0; ring < 128; ++ring) {
    const double elevation = (-45.0 + 90.0 * ring / 127) * rad;
    for (int col = -12; col <= 12; ++col) {
      const double az = (col + phase) * 2 * M_PI / 1024;
      const Eigen::Vector3d o(offset * std::cos(az), offset * std::sin(az), 0);
      const Eigen::Vector3d d(std::cos(elevation) * std::cos(az), std::cos(elevation) * std::sin(az), std::sin(elevation));
      const Eigen::Vector3d mo = pose.R.transpose() * (o - pose.t), md = pose.R.transpose() * d;
      double near = 1e30; int hit = -1;
      for (std::size_t i = 0; i < mesh.a.size(); ++i) {
        double rho;
        if (si::intersect(mo, md, mesh.a[i], mesh.b[i], mesh.c[i], rho) && rho < near) {near = rho; hit = static_cast<int>(i);}
      }
      if (hit < 0) {continue;}
      const int band = std::find(faces.begin(), faces.end(), hit) == faces.end() ? 0 : si::boxId(mesh, hit) + 1;
      const int index = ring * cloud.width + (col + cloud.width) % cloud.width;
      const Eigen::Vector3d point = o + (near + gaussian(rng)) * d;
      cloud.x[index] = point.x(); cloud.y[index] = point.y(); cloud.z[index] = point.z();
      cloud.valid[index] = 1; cloud.range[index] = point.norm();
      s.detection.roi_idx.push_back(index); s.detection.roi_band.push_back(band);
      s.detection.roi_edge.push_back(false);
    }
  }
  if (edge_pixels) {
    for (std::size_t j = 0; j < s.detection.roi_idx.size(); ++j) {
      const int index = s.detection.roi_idx[j], row = index / cloud.width, col = index % cloud.width;
      for (int step : {-1, 1}) {
        const int neighbor = row * cloud.width + (col + step + cloud.width) % cloud.width;
        if (!cloud.valid[neighbor] || std::abs(cloud.range[index] - cloud.range[neighbor]) > .05) {
          s.detection.roi_edge[j] = true;
        }
      }
    }
  }
  s.detection.valid = true; s.detection.base_center = {range, lateral, s.z};
  s.detection.zbase = s.z + 0.05; s.detection.yaw_h = yaw;
  return s;
}

oc::StepBlockIcpResult run(Scene & scene, const oc::StepBlockIcpParams & p, oc::TiltPrior & tilt)
{return oc::icpStepBlock(scene.cloud, scene.detection, mesh, faces, p, tilt);}
TEST(StepBlockSupportTilt, DisabledAndDiagnosticsPreserveOutput)
{
  auto scene = sample(2.0, 30 * rad, .001);
  oc::StepBlockIcpParams a, b;
  a.support_tilt_enable = b.support_tilt_enable = false;
  b.support_tilt_roll_deg = 25; b.support_tilt_pitch_deg = -20;
  b.support_tilt_std_deg = .01; b.support_tilt_limit_deg = .1;
  b.collect_diagnostics = true;
  oc::TiltPrior ta, tb;
  for (int i = 0; i < 3; ++i) {
    const auto ra = run(scene, a, ta), rb = run(scene, b, tb);
    EXPECT_EQ(ra.valid, rb.valid); EXPECT_EQ(ra.ambiguous, rb.ambiguous); EXPECT_EQ(ra.k, rb.k);
    EXPECT_EQ(ra.yaw, rb.yaw); EXPECT_EQ(ra.roll, rb.roll); EXPECT_EQ(ra.pitch, rb.pitch);
    EXPECT_TRUE(ra.t == rb.t); EXPECT_TRUE(ra.cov == rb.cov);
    EXPECT_TRUE(ta.mean == tb.mean); EXPECT_TRUE(ta.cov == tb.cov);
    EXPECT_TRUE(ra.diagnostics.hypotheses.empty()); EXPECT_EQ(rb.diagnostics.hypotheses.size(), 12u);
  }
}
TEST(StepBlockSupportTilt, RejectsOutsideTrials)
{
  auto scene = sample(2.0, 0, .001, 1, 15 * rad, -11 * rad);
  oc::StepBlockIcpParams p;
  p.support_tilt_enable = true; p.support_tilt_limit_deg = .25;
  p.support_tilt_std_deg = 100; p.collect_diagnostics = true;
  oc::TiltPrior tilt;
  const auto result = run(scene, p, tilt);
  EXPECT_GT(result.diagnostics.rejected_trials, 0);
  EXPECT_LE(result.diagnostics.support_tilt_deg, p.support_tilt_limit_deg + 1e-10);
  for (const auto & h : result.diagnostics.hypotheses) {EXPECT_TRUE(h.eligible);}
}
TEST(StepBlockSupportTilt, AmbiguousDoesNotUpdateTemporalPrior)
{
  auto scene = sample(2.0, 0, .001);
  oc::StepBlockIcpParams p;
  p.support_tilt_enable = true; p.ambiguity_margin = 1e10;
  oc::TiltPrior tilt;
  tilt.mean << .2 * rad, -.3 * rad;
  const auto original = tilt;
  const auto result = run(scene, p, tilt);
  ASSERT_TRUE(result.ambiguous); ASSERT_TRUE(result.valid) << result.verdict;
  EXPECT_TRUE(tilt.mean == original.mean); EXPECT_TRUE(tilt.cov == original.cov);
  p.support_tilt_enable = false;
  auto legacy_tilt = original;
  const auto legacy = run(scene, p, legacy_tilt);
  ASSERT_TRUE(legacy.valid); ASSERT_TRUE(legacy.ambiguous);
  EXPECT_FALSE(legacy_tilt.mean == original.mean);
  EXPECT_FALSE(legacy_tilt.cov == original.cov);
}
TEST(StepBlockSupportTilt, UprightBasinFromContaminatedPrior)
{
  auto scene = sample(2.0, 0, .001);
  oc::StepBlockIcpParams p;
  p.support_tilt_enable = true; p.collect_diagnostics = true;
  for (double sign : {-1.0, 1.0}) {
    oc::TiltPrior tilt; tilt.mean << sign * 15 * rad, sign * 11 * rad;
    auto legacy_tilt = tilt;
    auto legacy_params = p; legacy_params.support_tilt_enable = false;
    const auto legacy = run(scene, legacy_params, legacy_tilt);
    std::cout << "basin control sign=" << sign << " legacy=" << legacy.roll / rad << ','
              << legacy.pitch / rad << " yaw=" << legacy.yaw / rad << '\n';
    const auto result = run(scene, p, tilt);
    std::cout << "support=" << result.roll / rad << ',' << result.pitch / rad
              << " yaw=" << result.yaw / rad << '\n';
    EXPECT_TRUE(result.valid) << result.verdict;
    EXPECT_LT(std::hypot(result.roll, result.pitch), std::hypot(legacy.roll, legacy.pitch));
    EXPECT_LT(std::abs(result.yaw / rad), 1);
    EXPECT_LE(result.diagnostics.support_tilt_deg, 5);
    EXPECT_LT(std::abs(result.roll / rad), 5); EXPECT_LT(std::abs(result.pitch / rad), 5);
    EXPECT_GT(result.n_hit, 12);
  }
}
TEST(StepBlockSupportTilt, StrongContaminatedPriorBasinIsBlocked)
{
  auto scene = sample(2, 0, .001);
  for (double sign : {-1.0, 1.0}) {
    oc::TiltPrior legacy_tilt;
    legacy_tilt.mean << sign * 15 * rad, sign * 11 * rad;
    legacy_tilt.cov = Eigen::Matrix2d::Identity() * std::pow(.1 * rad, 2);
    auto supported_tilt = legacy_tilt;
    oc::StepBlockIcpParams p; p.support_tilt_enable = false;
    const auto legacy = run(scene, p, legacy_tilt);
    ASSERT_TRUE(legacy.valid) << legacy.verdict;
    EXPECT_GT(std::max(std::abs(legacy.roll), std::abs(legacy.pitch)) / rad, 10);
    p.support_tilt_enable = true; p.support_tilt_std_deg = .01;
    const auto result = run(scene, p, supported_tilt);
    ASSERT_TRUE(result.valid) << result.verdict;
    EXPECT_LT(std::hypot(result.roll, result.pitch) / rad, .5);
    EXPECT_LT(std::abs(result.yaw) / rad, 1);
  }
}
TEST(StepBlockSupportTilt, FrozenOutsideSupportIsInvalidAndPreservesPrior)
{
  auto scene = sample(2.0, 0);
  oc::StepBlockIcpParams p;
  p.support_tilt_enable = true; p.support_tilt_pitch_deg = 12;
  p.tilt_mode = "frozen"; p.collect_diagnostics = true;
  oc::TiltPrior tilt; const auto original = tilt;
  const auto result = run(scene, p, tilt);
  EXPECT_FALSE(result.valid); EXPECT_EQ(result.verdict, "support tilt limit");
  EXPECT_TRUE(tilt.mean == original.mean); EXPECT_TRUE(tilt.cov == original.cov);
}
TEST(StepBlockSupportTilt, NonzeroSupportUsesFixedSensorNormal)
{
  oc::StepBlockIcpParams p;
  p.support_tilt_enable = true; p.support_tilt_pitch_deg = 3;
  p.support_tilt_limit_deg = 1; p.collect_diagnostics = true;
  const Eigen::Vector3d normal(std::sin(3 * rad), 0, std::cos(3 * rad));
  for (double yaw : {0.0, 90.0, 180.0}) {
    const Eigen::Vector3d local = Eigen::AngleAxisd(-yaw * rad, Eigen::Vector3d::UnitZ()) * normal;
    const double roll = std::asin(-local.y()), pitch = std::atan2(local.x(), local.z());
    auto scene = sample(2, yaw * rad, .001, 1, roll, pitch);
    oc::TiltPrior tilt; tilt.mean << 0, 3 * rad;
    const auto result = run(scene, p, tilt);
    si::Vec5 pose; pose << result.t.x(), result.t.y(), result.roll, result.pitch, result.yaw;
    const Eigen::Vector3d up = si::Pose(pose, 0).R.col(2);
    const double angle = std::acos(std::clamp(up.dot(normal), -1.0, 1.0)) / rad;
    EXPECT_LE(angle, 1 + 1e-10);
    EXPECT_NEAR(result.diagnostics.support_tilt_deg, angle, 1e-9);
  }
}
TEST(StepBlockSupportTilt, NormalPriorJacobianAndYawInvariantCentre)
{
  const Eigen::Vector3d normal = (Eigen::AngleAxisd(3 * rad, Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(-2 * rad, Eigen::Vector3d::UnitX())) * Eigen::Vector3d::UnitZ();
  for (double yaw : {0.0, 90.0, 180.0}) {
    const Eigen::Vector3d local = Eigen::AngleAxisd(-yaw * rad, Eigen::Vector3d::UnitZ()) * normal;
    si::Vec5 x = si::Vec5::Zero();
    x[2] = std::asin(-local.y()); x[3] = std::atan2(local.x(), local.z()); x[4] = yaw * rad;
    EXPECT_NEAR(si::supportTiltResidual(si::Pose(x, 0), normal).residual.norm(), 0, 1e-14);
    for (double offset : {0.0, .3 * rad, 4 * rad}) {
      auto trial = x; trial[2] += offset;
      const auto analytic = si::supportTiltResidual(si::Pose(trial, 0), normal);
      for (int j = 0; j < 5; ++j) {
        auto plus = trial, minus = trial; plus[j] += 1e-6; minus[j] -= 1e-6;
        const Eigen::Vector3d derivative =
          (si::supportTiltResidual(si::Pose(plus, 0), normal).residual -
          si::supportTiltResidual(si::Pose(minus, 0), normal).residual) / 2e-6;
        EXPECT_LT((derivative - analytic.jacobian.col(j)).norm(), 1e-7);
      }
    }
  }
}
TEST(StepBlockSupportTilt, SupportInformationDoesNotReenterTemporalCovariance)
{
  auto scene = sample(2, 0, .001);
  oc::StepBlockIcpParams p; p.support_tilt_enable = true; p.ambiguity_margin = 0;
  oc::TiltPrior tilt;
  const auto result = run(scene, p, tilt);
  ASSERT_TRUE(result.valid); ASSERT_FALSE(result.ambiguous);
  // The returned posterior contains the support constraint; the propagated temporal covariance does not.
  EXPECT_GT((tilt.cov - result.cov.block<2, 2>(2, 2)).trace(), 1e-7);
}
TEST(StepBlockSupportTilt, InvalidEnabledParametersAreRejected)
{
  auto scene = sample(2, 0);
  for (double sigma : {0.0, -1.0, std::numeric_limits<double>::infinity()}) {
    oc::StepBlockIcpParams p; p.support_tilt_enable = true; p.support_tilt_std_deg = sigma;
    oc::TiltPrior tilt;
    EXPECT_THROW(run(scene, p, tilt), std::invalid_argument);
  }
  for (double limit : {0.0, -1.0, 181.0, std::numeric_limits<double>::quiet_NaN()}) {
    oc::StepBlockIcpParams p; p.support_tilt_enable = true; p.support_tilt_limit_deg = limit;
    oc::TiltPrior tilt;
    EXPECT_THROW(run(scene, p, tilt), std::invalid_argument);
  }
}
}  // namespace
