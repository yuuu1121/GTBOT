#include <gtest/gtest.h>
#include <random>
#include "ouster_cluster/step_block_icp.hpp"

namespace si = ouster_cluster::step_icp;

TEST(StepBlockIcpCov, ZeroExcessPreservesLegacy)
{
  si::Mat5 h = si::Mat5::Identity();
  h(0, 4) = h(4, 0) = .2;
  const Eigen::Matrix2d prior = Eigen::Matrix2d::Identity() * 2;
  const auto legacy = si::posteriorCovariance(h, prior, 1, false);
  EXPECT_TRUE(si::clusterCovariance(legacy, si::Mat5::Zero()).isApprox(legacy, 1e-14));
  si::Mat5 expected = h;
  expected.block<2, 2>(2, 2) += prior;
  EXPECT_TRUE(legacy.isApprox(expected.inverse(), 1e-12));
}

TEST(StepBlockIcpCov, RowCorrelatedFaceSceneCoverage)
{
  // Linearized planar face: normal translation + y*yaw, eight scan rows.
  // Each row has a common range offset and a common range ramp across columns.
  std::mt19937 rng(7152);
  std::normal_distribution<double> noise(0, 1);
  int covered = 0, legacy_covered = 0;
  double error2 = 0, variance = 0;
  constexpr int trials = 600, rows = 8, cols = 20;
  for (int trial = 0; trial < trials; ++trial) {
    si::Mat5 h = si::Mat5::Zero(); si::Vec5 g = si::Vec5::Zero();
    std::vector<si::Vec5> jacobians;
    std::vector<double> observations;
    for (int row = 0; row < rows; ++row) {
      const double offset = noise(rng), ramp = noise(rng);
      for (int col = 0; col < cols; ++col) {
        const double y = .115 * (col - 9.5) / 19;
        si::Vec5 j = si::Vec5::Zero(); j[0] = 1 / .0041; j[4] = y / .0041;
        const double u = offset + ramp * (col - 9.5) / 9.5 + .3 * noise(rng);
        h += j * j.transpose(); g += j * u;
        jacobians.push_back(j); observations.push_back(u);
      }
    }
    h(1, 1) = 1e6;
    const auto nominal = si::posteriorCovariance(h, Eigen::Matrix2d::Identity(), 1, true);
    const si::Vec5 fitted = nominal * g;
    si::CovarianceScores scores;
    for (int i = 0; i < rows * cols; ++i) {
      scores.add(i, cols, observations[i] - jacobians[i].dot(fitted), jacobians[i], 1);
    }
    const si::Mat5 covariance = si::clusterCovariance(nominal,
      si::clusterMeat(scores.rows, nominal) - scores.independent) + si::clusterCovariance(nominal,
      si::clusterMeat(scores.cols, nominal) - scores.independent) - nominal;
    covered += std::abs(fitted[4]) <= 1.96 * std::sqrt(covariance(4, 4));
    legacy_covered += std::abs(fitted[4]) <= 1.96 * std::sqrt(nominal(4, 4));
    error2 += fitted[4] * fitted[4]; variance += covariance(4, 4);
    EXPECT_TRUE(covariance.isApprox(covariance.transpose(), 1e-12));
    EXPECT_GE(covariance.selfadjointView<Eigen::Lower>().eigenvalues().minCoeff(), -1e-12);
    EXPECT_GT(std::abs(covariance(0, 4)), 0);
  }
  std::cout << "coverage=" << double(covered) / trials << " legacy=" << double(legacy_covered) / trials
            << " whitened_aggregate=" << std::sqrt(error2 / variance) << '\n';
  EXPECT_GE(double(covered) / trials, .90);
  EXPECT_LE(double(covered) / trials, .99);
  EXPECT_GT(covered, legacy_covered);
  EXPECT_LT(std::sqrt(error2 / variance), 1.2);
}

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
}

TEST(StepBlockIcpCov, LegacyGoldenAndPoseSequenceInvariant)
{
  auto scene = sample(2, M_PI, .0041, 17);
  oc::StepBlockIcpParams legacy, corrected;
  legacy.quadrant_mode = corrected.quadrant_mode = "cost";
  legacy.support_tilt_enable = corrected.support_tilt_enable = false;
  EXPECT_EQ(legacy.cov_model, 0);
  corrected.cov_model = 1;
  oc::TiltPrior old_tilt, new_tilt;
  // Captured by compiling the pre-change header, same deterministic CAD scene.
  si::Mat5 golden;
  golden <<
    2.3113371106421784e-6, -2.7541105745003334e-7, 7.1832023870949937e-7, 1.6608772634965441e-5, -3.1415695217014928e-6,
    -2.7541105745003334e-7, 1.2859937781246156e-5, -6.6660958708404035e-5, -9.2240044743344781e-7, 2.8676748947690586e-5,
    7.1832023870949937e-7, -6.6660958708404035e-5, .00044549947954799623, 9.0991354748866969e-7, 3.693942057026634e-6,
    1.6608772634965441e-5, -9.2240044743344781e-7, 9.0991354748866969e-7, .00014261666876945708, -1.7148040978666247e-5,
    -3.1415695217014928e-6, 2.8676748947690583e-5, 3.693942057026634e-6, -1.7148040978666253e-5, .00051921822093088394;
  for (int frame = 0; frame < 5; ++frame) {
    const auto a = oc::icpStepBlock(scene.cloud, scene.detection, mesh, faces, legacy, old_tilt);
    const auto c = oc::icpStepBlock(scene.cloud, scene.detection, mesh, faces, corrected, new_tilt);
    ASSERT_TRUE(a.valid); ASSERT_TRUE(c.valid);
    if (frame == 0) {EXPECT_TRUE(a.cov.isApprox(golden, 1e-10));}
    EXPECT_DOUBLE_EQ(a.yaw, c.yaw);
    EXPECT_TRUE((a.t.array() == c.t.array()).all());
    EXPECT_TRUE((old_tilt.mean.array() == new_tilt.mean.array()).all());
    EXPECT_TRUE((old_tilt.cov.array() == new_tilt.cov.array()).all());
    EXPECT_TRUE(c.cov.isApprox(c.cov.transpose(), 1e-12));
    EXPECT_GE(c.cov.selfadjointView<Eigen::Lower>().eigenvalues().minCoeff(), -1e-12);
  }
}
