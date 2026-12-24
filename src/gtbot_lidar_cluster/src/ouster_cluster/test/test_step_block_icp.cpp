#include <sys/resource.h>
#include <gtest/gtest.h>
#include <random>
#include <iostream>
#include "ouster_cluster/step_block_icp.hpp"

namespace
{
namespace oc = ouster_cluster;
namespace si = oc::step_icp;
const oc::TriMesh mesh = oc::loadBinaryStl(STEP_BLOCK_MODEL);
const auto faces = oc::selectFitFaces(mesh);
constexpr double rad = M_PI / 180;
oc::StepBlockIcpParams legacyParams()
{oc::StepBlockIcpParams p; p.quadrant_mode = "cost"; p.support_tilt_enable = false; return p;}
struct Scene {oc::OrganizedCloud cloud; oc::StepBlockResult detection; si::Vec5 truth; double z = -0.40;};
void add(Scene & s, const Eigen::Vector3d & point, int band, bool edge)
{
  auto & c = s.cloud;
  s.detection.roi_idx.push_back(static_cast<int>(c.x.size()));
  s.detection.roi_band.push_back(band); s.detection.roi_edge.push_back(edge);
  c.x.push_back(point.x()); c.y.push_back(point.y()); c.z.push_back(point.z());
  c.valid.push_back(1); c.range.push_back(point.norm()); c.refl.push_back(0);
}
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
oc::StepBlockIcpResult solve(Scene & s, oc::TiltPrior * prior = nullptr)
{
  oc::TiltPrior local;
  return oc::icpStepBlock(s.cloud, s.detection, mesh, faces, legacyParams(), prior ? *prior : local);
}
double yawError(const oc::StepBlockIcpResult & r, const Scene & s)
{return std::abs(std::remainder(r.yaw - s.truth[4], 2 * M_PI));}
double positionError(const oc::StepBlockIcpResult & r, const Scene & s)
{return (r.t.head<2>() - s.truth.head<2>()).norm();}
double variance(const std::vector<double> & values)
{
  const double mean = std::accumulate(values.begin(), values.end(), 0.0) / values.size();
  double sum = 0; for (double v : values) {sum += (v - mean) * (v - mean);}
  return sum / (values.size() - 1);
}
// Organized CAD-exact scene with background returns; the detector assigns every ROI label.
Scene arbitrationScene(double range, double yaw, double phase = 0)
{
  Scene s; const double azimuth = -167 * rad;
  s.truth << range * std::cos(azimuth), range * std::sin(azimuth), 0, 0, yaw;
  const si::Pose pose(s.truth, s.z);
  auto & c = s.cloud; c.width = 1024; c.height = 128;
  const int size = c.width * c.height;
  c.x.resize(size); c.y.resize(size); c.z.resize(size);
  c.range.resize(size); c.refl.resize(size); c.valid.assign(size, 1);
  for (int row = 0; row < c.height; ++row) {
    const double el = (-45.0 + 90.0 * row / 127) * rad;
    for (int col = 0; col < c.width; ++col) {
      const int i = row * c.width + col;
      const double az = (col + phase) * 2 * M_PI / c.width;
      const Eigen::Vector3d o(.027116 * std::cos(az), .027116 * std::sin(az), 0);
      const Eigen::Vector3d d(std::cos(el) * std::cos(az), std::cos(el) * std::sin(az), std::sin(el));
      double nearest = d.z() < 0 ? std::min(5.0, -.75 / d.z()) : 5.0;
      int hit = -1;
      if (std::abs(std::remainder(az - azimuth, 2 * M_PI)) < .1) {
        const Eigen::Vector3d mo = pose.R.transpose() * (o - pose.t), md = pose.R.transpose() * d;
        for (std::size_t j = 0; j < mesh.a.size(); ++j) {
          double rho;
          if (si::intersect(mo, md, mesh.a[j], mesh.b[j], mesh.c[j], rho) && rho < nearest) {
            nearest = rho; hit = static_cast<int>(j);
          }
        }
      }
      const Eigen::Vector3d p = o + nearest * d;
      c.x[i] = p.x(); c.y[i] = p.y(); c.z[i] = p.z(); c.range[i] = p.norm();
      c.refl[i] = hit >= 0 && p.z() < s.z + .05 + 1e-6 ? 200 : 30;
      if (hit >= 0) {
        s.detection.roi_idx.push_back(i);
        s.detection.roi_band.push_back(std::find(faces.begin(), faces.end(), hit) == faces.end() ? 0 : si::boxId(mesh, hit) + 1);
      }
    }
  }
  // First/last target return per row is a silhouette pixel. Keep the clean mask
  // fixed when adding noise; it is sampler metadata, never passed to either fit.
  for (int i : s.detection.roi_idx) {
    const int row = i / c.width, col = i % c.width;
    const int left = row * c.width + (col + c.width - 1) % c.width;
    const int right = row * c.width + (col + 1) % c.width;
    s.detection.roi_edge.push_back(c.range[left] > c.range[i] + .2 || c.range[right] > c.range[i] + .2);
  }
  return s;
}
TEST(StepBlockIcp, SyntheticHeadingArbitration)
{
  for (const auto & view : {std::pair<double, double>{1.8, -93}, {2.7, -122}, {2.7, -149}}) {
    const double range = view.first, yaw = view.second * rad;
    // -93 degrees is 16 degrees off the lower face normal at azimuth -167.
    // -122 is a two-face 45-degree control. Also retain -149 (bag-like yaw):
    // its sparse narrow face disappears from this synthetic grid after edge masking.
    const auto clean = arbitrationScene(range, yaw);
    oc::StepBlockParams clean_params; clean_params.edge_mode = 0;
    const auto clean_detector = oc::detectStepBlock(clean.cloud, clean_params);
    ASSERT_TRUE(clean_detector.valid);
    oc::TiltPrior clean_tilt;
    const auto clean_icp = oc::icpStepBlock(clean.cloud, clean_detector, mesh, faces, legacyParams(), clean_tilt);
    // The protected detector bias is reported below, per coordinator revision.
    // A fixed phase has a static quantization offset; bias is measured over phases.
    std::mt19937 phase_rng(731);
    std::uniform_real_distribution<double> phase_distribution(0, 1);
    std::vector<double> phase_bias;
    const double half_column = range * M_PI / 1024;
    const double visible_half_width = .030;  // Narrower upper-box face, metres.
    const double yaw_bound = std::atan(half_column / visible_half_width);
    const Eigen::Vector2d lateral(-std::sin(-167 * rad), std::cos(-167 * rad));
    for (int phase_index = 0; phase_index < 256; ++phase_index) {
      const auto phased = arbitrationScene(range, yaw, phase_distribution(phase_rng));
      const auto detection = oc::detectStepBlock(phased.cloud, clean_params);
      ASSERT_TRUE(detection.valid);
      oc::TiltPrior phase_tilt;
      const auto result = oc::icpStepBlock(phased.cloud, detection, mesh, faces, legacyParams(), phase_tilt);
      EXPECT_TRUE(result.valid);
      const double error = std::remainder(result.yaw - yaw, 2 * M_PI);
      phase_bias.push_back(error / rad);
      EXPECT_LE(std::abs(error), yaw_bound);
      EXPECT_LE(std::abs(lateral.dot(result.t.head<2>() - phased.truth.head<2>())), half_column);
    }
    const double mean_bias = std::accumulate(phase_bias.begin(), phase_bias.end(), 0.0) / phase_bias.size();
    std::cout << "HeadingPhaseAverage range=" << range << " truth_yaw_deg=" << yaw / rad
              << " phases=" << phase_bias.size() << " mean_bias_deg=" << mean_bias
              << " half_column_mm=" << half_column * 1000 << " visible_half_width_mm=" << visible_half_width * 1000
              << " yaw_bound_deg=" << yaw_bound / rad << '\n';
    EXPECT_LT(std::abs(mean_bias), .5);
    EXPECT_GT(clean_icp.adjacent_background, 0);
    EXPECT_TRUE(clean_icp.valid);
    oc::TiltPrior noedge_tilt; oc::StepBlockIcpParams noedge_params; noedge_params.quadrant_mode = "cost"; noedge_params.support_tilt_enable = false;
    noedge_params.silhouette_enable = false; noedge_params.extent_enable = false;
    const auto noedge_icp = oc::icpStepBlock(clean.cloud, clean_detector, mesh, faces, noedge_params, noedge_tilt);
    std::cout << "HeadingNoiseFree range=" << range << " truth_yaw_deg=" << yaw / rad
              << " detector_bias_deg=" << std::remainder(clean_detector.yaw_h - yaw, 2 * M_PI) / rad
              << " icp_bias_deg=" << std::remainder(clean_icp.yaw - yaw, 2 * M_PI) / rad
              << " silhouette_active=" << clean_icp.silhouette_active << " face_xy_ratio=" << clean_icp.face_xy_ratio
              << " noedge_valid=" << noedge_icp.valid
              << " noedge_icp_bias_deg=" << std::remainder(noedge_icp.yaw - yaw, 2 * M_PI) / rad << '\n';
    for (bool mixed : {false, true}) {
      std::vector<double> detector_error, icp_error, lower, upper, mixed_count;
      std::vector<double> z_error, oracle_z_error, frozen_error, noextent_error, roll, pitch;
      oc::StepBlockParams params; params.edge_mode = 0;
      oc::TiltPrior tilt; oc::StepBlockResult prior; oc::StepBlockZbaseLock lock;
      oc::TiltPrior oracle_tilt, frozen_tilt, noextent_tilt;
      double previous_yaw = 0; bool have_yaw = false;
      for (int frame = 0; frame < 100; ++frame) {
        auto cloud = clean.cloud;
        std::mt19937 noise_rng(5000 + frame), mix_rng(6000 + frame);
        std::normal_distribution<double> noise(0, .0041);
        std::bernoulli_distribution contaminate(.2);
        int n_mixed = 0;
        for (std::size_t j = 0; j < clean.detection.roi_idx.size(); ++j) {
          const int i = clean.detection.roi_idx[j];
          auto ray = si::recoverRay({cloud.x[i], cloud.y[i], cloud.z[i]}, .027116);
          // Same +20 mm radial mixture as MixedPixelsAndBackground, restricted
          // to silhouette pixels here; probability is per edge pixel, not all points.
          const bool edge_mix = mixed && clean.detection.roi_edge[j] && contaminate(mix_rng);
          const Eigen::Vector3d p = ray.o + (ray.rho + noise(noise_rng) + (edge_mix ? .02 : 0)) * ray.d;
          cloud.x[i] = p.x(); cloud.y[i] = p.y(); cloud.z[i] = p.z(); cloud.range[i] = p.norm();
          n_mixed += edge_mix;
        }
        const auto detector = oc::detectStepBlock(cloud, params, prior.valid ? &prior : nullptr, &lock);
        ASSERT_TRUE(detector.valid) << range << ' ' << mixed << ' ' << frame << ' ' << detector.verdict;
        const auto icp = oc::icpStepBlock(cloud, detector, mesh, faces, legacyParams(), tilt, have_yaw ? &previous_yaw : nullptr);
        ASSERT_TRUE(icp.valid) << range << ' ' << mixed << ' ' << frame << ' ' << icp.verdict;
        // Diagnosis only: isolate the externally fixed z and the estimated tilt.
        // Neither control changes the deployed estimator or its primary table.
        auto oracle = detector; oracle.zbase = clean.z + .05;
        const auto oracle_icp = oc::icpStepBlock(cloud, oracle, mesh, faces, legacyParams(), oracle_tilt);
        oc::StepBlockIcpParams frozen_params; frozen_params.quadrant_mode = "cost"; frozen_params.support_tilt_enable = false; frozen_params.tilt_mode = "frozen";
        const auto frozen = oc::icpStepBlock(cloud, detector, mesh, faces, frozen_params, frozen_tilt);
        oc::StepBlockIcpParams noextent_params; noextent_params.quadrant_mode = "cost"; noextent_params.support_tilt_enable = false; noextent_params.extent_enable = false;
        const auto noextent = oc::icpStepBlock(cloud, detector, mesh, faces, noextent_params, noextent_tilt);
        ASSERT_TRUE(oracle_icp.valid); ASSERT_TRUE(frozen.valid); ASSERT_TRUE(noextent.valid);
        z_error.push_back((detector.zbase - clean.z - .05) * 1000);
        oracle_z_error.push_back(std::remainder(oracle_icp.yaw - yaw, 2 * M_PI) / rad);
        frozen_error.push_back(std::remainder(frozen.yaw - yaw, 2 * M_PI) / rad);
        noextent_error.push_back(std::remainder(noextent.yaw - yaw, 2 * M_PI) / rad);
        roll.push_back(icp.roll / rad); pitch.push_back(icp.pitch / rad);
        detector_error.push_back(std::remainder(detector.yaw_h - yaw, 2 * M_PI) / rad);
        icp_error.push_back(std::remainder(icp.yaw - yaw, 2 * M_PI) / rad);
        lower.push_back(detector.lower_count); upper.push_back(detector.upper_count); mixed_count.push_back(n_mixed);
        prior = detector; previous_yaw = icp.yaw; have_yaw = true;
      }
      const auto mean = [](const std::vector<double> & v) {return std::accumulate(v.begin(), v.end(), 0.0) / v.size();};
      std::cout << "HeadingArbitration range=" << range << " azimuth_deg=-167 truth_yaw_deg=" << yaw / rad
                << " mixed=" << mixed << " frames=" << detector_error.size()
                << " lower_mean=" << mean(lower) << " upper_mean=" << mean(upper) << " mixed_mean=" << mean(mixed_count)
                << " detector_bias_deg=" << mean(detector_error) << " detector_std_deg=" << std::sqrt(variance(detector_error))
                << " icp_bias_deg=" << mean(icp_error) << " icp_std_deg=" << std::sqrt(variance(icp_error)) << '\n';
      std::cout << "HeadingControls range=" << range << " truth_yaw_deg=" << yaw / rad << " mixed=" << mixed
                << " z_bias_mm=" << mean(z_error) << " oracle_z_icp_bias_deg=" << mean(oracle_z_error)
                << " frozen_icp_bias_deg=" << mean(frozen_error)
                << " noextent_icp_bias_deg=" << mean(noextent_error)
                << " roll_mean_deg=" << mean(roll) << " pitch_mean_deg=" << mean(pitch) << '\n';
    }
  }
}
TEST(StepBlockIcp, MeshUnitsAndFaceMask)
{
  ASSERT_EQ(mesh.a.size(), 312u); ASSERT_EQ(faces.size(), 16u);
  double lo = 1, hi = -1; int lower = 0;
  for (std::size_t i = 0; i < mesh.a.size(); ++i) {for (const auto & v : {mesh.a[i], mesh.b[i], mesh.c[i]}) {lo = std::min(lo, v.z()); hi = std::max(hi, v.z());}}
  EXPECT_NEAR(lo, 0, 1e-8); EXPECT_NEAR(hi, .230, 1e-8);
  for (int i : faces) {EXPECT_LT(std::abs(mesh.n[i].z()), 1e-3); lower += si::boxId(mesh, i) == 0;}
  EXPECT_EQ(lower, 8); const auto edges = si::modelEdges(mesh, faces);
  EXPECT_EQ(edges[0].size(), 4u); EXPECT_EQ(edges[1].size(), 4u);
}
TEST(StepBlockIcp, RayRecoveryMatchesSampler)
{
  for (double az : {-0.3, 0.0, .5}) {for (double el : {-0.3, .1}) {
    const Eigen::Vector3d o(.027116 * std::cos(az), .027116 * std::sin(az), 0);
    const Eigen::Vector3d d(std::cos(el) * std::cos(az), std::cos(el) * std::sin(az), std::sin(el));
    const auto r = si::recoverRay(o + 2.7 * d, .027116);
    EXPECT_LT((r.o - o).norm(), 1e-6); EXPECT_LT((r.d - d).norm(), 1e-6); EXPECT_NEAR(r.rho, 2.7, 1e-6);
  }}
}
TEST(StepBlockIcp, JacobianMatchesNumeric)
{
  si::Vec5 x; x << 2.7, .05, .02, -.03, .37;
  const auto ray = si::recoverRay({2.65, .02, -.28}, .027116);
  for (bool edge : {false, true}) {
    si::Vec5 analytic, numeric;
    auto residual = [&](const si::Vec5 & theta, si::Vec5 * j) {
        const si::Pose p(theta, -.4);
        return edge ? si::edgeResidual(ray, p, {.0575, .0575}, j) :
          si::faceResidual(ray, p, mesh.a[faces[0]], mesh.n[faces[0]], {}, j);
      };
    residual(x, &analytic);
    for (int j = 0; j < 5; ++j) {
      auto a = x, b = x; a[j] += 1e-6; b[j] -= 1e-6;
      numeric[j] = (residual(a, nullptr) - residual(b, nullptr)) / 2e-6;
    }
    EXPECT_LT((analytic - numeric).norm() / numeric.norm(), 1e-5);
  }
}
TEST(StepBlockIcp, CachedIntersectionsMatchTriangleReference)
{
  const auto triangles = si::prepareTriangles(mesh, faces);
  std::mt19937 rng(123); std::uniform_real_distribution<double> offset(-.15, .15);
  for (const auto & triangle : triangles) {
    for (int i = 0; i < 100; ++i) {
      const Eigen::Vector3d origin(-1, offset(rng), offset(rng) + .12);
      const Eigen::Vector3d direction = (Eigen::Vector3d(offset(rng), offset(rng), .12) - origin).normalized();
      double expected = 0, actual = 0;
      const int j = triangle.index;
      const bool hit = si::intersect(origin, direction, mesh.a[j], mesh.b[j], mesh.c[j], expected);
      EXPECT_EQ(si::intersectPrepared(origin, direction, triangle, actual), hit);
      if (hit) {EXPECT_NEAR(actual, expected, 1e-10);}
    }
  }
}
TEST(StepBlockIcp, ResidualVarianceMatchesModel)
{
  std::mt19937 rng(74); std::normal_distribution<double> g(0, .0041);
  oc::StepBlockIcpParams params; params.quadrant_mode = "cost"; params.support_tilt_enable = false; params.angular_floor_deg = 0; params.surface_floor = 0;
  const si::Pose pose(si::Vec5::Zero(), 0);
  const auto reference = si::recoverRay({2.7, 0, 0}, params.beam_origin_offset);
  for (double angle : {0., 45., 75.}) {
    const Eigen::Vector3d normal(std::cos(angle * rad), std::sin(angle * rad), 0);
    const double expected = si::variance(reference, normal, params);
    std::vector<double> residuals;
    for (int i = 0; i < 2000; ++i) {
      const auto ray = si::recoverRay(reference.p + g(rng) * reference.d, params.beam_origin_offset);
      residuals.push_back(si::faceResidual(ray, pose, reference.p, normal, params) *
        std::sqrt(si::variance(ray, normal, params)));
    }
    EXPECT_NEAR(variance(residuals) / expected, 1, .1);
  }
}
TEST(StepBlockIcp, NoiseFreeRecoversPose)
{
  for (double range : {1.8, 2.7}) {for (double yaw : {0., 22.5, 45., 67.5}) {for (double sign : {-1., 1.}) {
    auto s = sample(range, yaw * rad, 0, 1, sign * 2 * rad, -sign * 2 * rad);
    s.detection.base_center.x() += sign * .02; s.detection.base_center.y() -= sign * .02;
    s.detection.yaw_h += sign * 10 * rad;
    // Solver-only recovery: the authorized wide prior avoids single-frame MAP bias.
    oc::TiltPrior wide; wide.cov = Eigen::Matrix2d::Identity() * std::pow(30 * rad, 2);
    const auto r = solve(s, &wide);
    SCOPED_TRACE(::testing::Message() << "range=" << range << " yaw=" << yaw << " sign=" << sign << " estimate=" << r.t.transpose() << " rpy=" << r.roll / rad << "," << r.pitch / rad << "," << r.yaw / rad << " hits=" << r.n_hit << " miss=" << r.n_miss << " cost=" << r.cost << " iterations=" << r.iterations);
    EXPECT_TRUE(r.valid) << range << ' ' << yaw << ' ' << sign << ' ' << r.verdict;
    EXPECT_LT(std::abs(r.t.x() - s.truth[0]), .0005);
    const double half_column = range * M_PI / 1024;
    // Quantized silhouette endpoints allow one full OS0 column of lateral error.
    EXPECT_LE(std::abs(r.t.y() - s.truth[1]), 2 * half_column);
    EXPECT_LE(std::abs(r.t.y() - s.truth[1]), 2 * std::sqrt(r.cov(1, 1)));
    const double yaw_bound = std::atan(half_column / .030);
    EXPECT_LE(yawError(r, s), yaw_bound); EXPECT_EQ(r.k, 0);
    EXPECT_LE(std::abs(r.roll - s.truth[2]), 3 * std::sqrt(r.cov(2, 2)));
    EXPECT_LE(std::abs(r.pitch - s.truth[3]), 3 * std::sqrt(r.cov(3, 3)));
  }}}
  auto q = sample(2.7, 0, 0, 1, 0, 0, true, true, 0.37 * 2.7 * 2 * M_PI / 1024);
  const auto r = solve(q);
  // Apply the same full-column bound to a sub-column lateral phase.
  EXPECT_LT(std::abs(r.t.y() - q.truth[1]), 2 * 2.7 * M_PI / 1024);
  EXPECT_LE(std::abs(r.t.y() - q.truth[1]), 2 * std::sqrt(r.cov(1, 1)));
}
TEST(StepBlockIcp, PerturbedInitAndQuadrants)
{
  // This explicitly exercises legacy cost-mode quadrant search, not detector mode;
  // keep its perturbations and yaw bound until the within-quadrant failure is fixed.
  std::vector<double> errors; int correct = 0, total = 0, unflagged = 0; double max_yaw = 0;
  for (double range : {1.8, 2.7}) {for (double yaw : {0., 22.5, 45., 67.5}) {for (int seed = 0; seed < 20; ++seed) {
    auto s = sample(range, yaw * rad, .004, seed, (seed % 2 ? 2 : -2) * rad, 2 * rad);
    const int quadrant = seed % 4; s.detection.yaw_h += quadrant * M_PI_2 + (seed % 2 ? 10 : -10) * rad;
    s.detection.base_center.x() += seed % 2 ? .02 : -.02; s.detection.base_center.y() += seed % 2 ? -.02 : .02;
    const auto r = solve(s); ++total;
    EXPECT_TRUE(r.valid) << "range=" << range << " yaw=" << yaw << " seed=" << seed << " verdict=" << r.verdict;
    const bool right = yawError(r, s) < M_PI / 4 && r.k == (4 - quadrant) % 4;
    correct += right; unflagged += !right && !r.ambiguous;
    if (range == 2.7 && yawError(r, s) / rad > 5) {std::cout << "large_yaw seed=" << seed << " view=" << yaw << " quadrant=" << quadrant << " selected_k=" << r.k << " initial_yaw=" << s.detection.yaw_h / rad << " fitted_yaw=" << std::remainder(r.yaw / rad, 360.) << " error=" << yawError(r, s) / rad << " misses=" << r.n_miss << " cost=" << r.cost << "\n";}
    if (right) {errors.push_back(positionError(r, s)); if (range == 2.7) {max_yaw = std::max(max_yaw, yawError(r, s) / rad);}}
  }}}
  const double median = oc::stepBlockPercentile(errors, .5);
  std::cout << "PerturbedInitAndQuadrants median_mm=" << median * 1000 << " max_yaw_2.7m_deg=" << max_yaw << " correct=" << correct << '/' << total << " unflagged=" << unflagged << '\n';
  EXPECT_LT(median, .003); EXPECT_LT(max_yaw, 2.5); EXPECT_GE(correct, .95 * total); EXPECT_EQ(unflagged, 0);
}
TEST(StepBlockIcp, SilhouetteTermFixesFaceOn)
{
  std::vector<double> y;
  for (int seed = 0; seed < 50; ++seed) {auto s = sample(2.7, 0, .004, seed); const auto r = solve(s); y.push_back(r.t.y());}
  EXPECT_LT(std::sqrt(variance(y)), .008);
  auto s = sample(2.7, 0, 0, 1, 0, 0, false);
  oc::StepBlockIcpParams off; off.quadrant_mode = "cost"; off.support_tilt_enable = false; off.silhouette_enable = false; off.extent_enable = false;
  oc::TiltPrior prior; const auto r = oc::icpStepBlock(s.cloud, s.detection, mesh, faces, off, prior);
  EXPECT_FALSE(r.valid); EXPECT_EQ(r.verdict, "unobservable"); EXPECT_LT(r.rank, 3);
}
TEST(StepBlockIcp, CovarianceScaleDoesNotInflatePrior)
{
  si::Mat5 measurement = si::Mat5::Identity();
  measurement(2, 2) = 0;  // An unmeasured tilt must retain its predicted variance.
  const Eigen::Matrix2d info = Eigen::Matrix2d::Identity() * 100;
  const auto covariance = si::posteriorCovariance(measurement, info, 25, false);
  EXPECT_NEAR(covariance(2, 2), .01, 1e-12);
  EXPECT_NEAR(covariance(3, 3), 1 / (100.0 + 1.0 / 25), 1e-12);
  EXPECT_NEAR(covariance(0, 0), 25, 1e-12);
}
TEST(StepBlockIcp, SilhouetteGateUsesConvergedFaceTranslationInformation)
{
  for (double yaw : {0.0, 45.0}) {
    auto scene = sample(2.7, yaw * rad);
    oc::TiltPrior prior;
    oc::StepBlockIcpParams gated; gated.quadrant_mode = "cost"; gated.support_tilt_enable = false; gated.bracket_gate_mode = "auto";
    const auto result = oc::icpStepBlock(scene.cloud, scene.detection, mesh, faces, gated, prior);
    EXPECT_TRUE(result.valid) << result.verdict;
    if (yaw == 0) {
      EXPECT_LT(result.face_xy_ratio, .05); EXPECT_TRUE(result.silhouette_active);
      EXPECT_GT(result.n_edge, 0); EXPECT_LT(result.rank, 3);
    } else {
      EXPECT_GE(result.face_xy_ratio, .05); EXPECT_FALSE(result.silhouette_active);
      EXPECT_EQ(result.n_edge, 0);
    }
    oc::StepBlockIcpParams disabled; disabled.quadrant_mode = "cost"; disabled.support_tilt_enable = false; disabled.silhouette_enable = false;
    prior = {};
    const auto noedge = oc::icpStepBlock(scene.cloud, scene.detection, mesh, faces, disabled, prior);
    EXPECT_FALSE(noedge.silhouette_active); EXPECT_EQ(noedge.n_edge, 0);
  }
}
TEST(StepBlockIcp, GroupScalesApplyToCostGradientAndInformation)
{
  const auto scene = sample(2.7, 45 * rad, .004, 4);
  std::vector<si::Ray> rays;
  for (std::size_t j = 0; j < scene.detection.roi_idx.size(); ++j) {
    const int band = scene.detection.roi_band[j];
    if (band != 1 && band != 2) {continue;}
    const int i = scene.detection.roi_idx[j];
    auto ray = si::recoverRay({scene.cloud.x[i], scene.cloud.y[i], scene.cloud.z[i]}, .027116);
    ray.index = i; ray.band = band; ray.edge = scene.detection.roi_edge[j]; rays.push_back(ray);
  }
  const auto edges = si::modelEdges(mesh, faces);
  const auto brackets = si::extentBrackets(scene.cloud, rays, .2);
  ASSERT_GT(brackets.size(), 0u);
  auto outside = scene.truth; outside[1] += .02;
  const auto both = si::evaluate(rays, mesh, faces, edges, outside, scene.z, {}, 1, 1, &brackets);
  oc::StepBlockIcpParams face_params; face_params.quadrant_mode = "cost"; face_params.support_tilt_enable = false; face_params.silhouette_enable = false; face_params.extent_enable = false;
  const auto face = si::evaluate(rays, mesh, faces, edges, outside, scene.z, face_params, 1, 1, &brackets);
  const auto scaled = si::evaluate(rays, mesh, faces, edges, outside, scene.z, {}, 9, 4, &brackets);
  ASSERT_GT(both.extent_chi2, 0);
  EXPECT_NEAR(scaled.cost, face.cost / 9 + (both.cost - face.cost) / 4, 1e-9);
  EXPECT_LT((scaled.H - face.H / 9 - (both.H - face.H) / 4).norm(), 1e-8);
  EXPECT_LT((scaled.g - face.g / 9 - (both.g - face.g) / 4).norm(), 1e-8);
  EXPECT_NEAR(scaled.face_chi2, both.face_chi2, 1e-12);
  EXPECT_NEAR(scaled.extent_chi2, both.extent_chi2, 1e-12);
}
TEST(StepBlockIcp, ExtentHingesRespectBothIntervalSides)
{
  si::Vec5 x; x << 2.7, 0, 0, 0, 0;
  for (double side : {-1.0, 1.0}) {
    si::ExtentBracket bracket;
    bracket.inner = si::recoverRay({2.6425, side * .050, -.30}, .027116);
    bracket.outer = si::recoverRay({2.6425, side * .065, -.30}, .027116);
    bracket.side = side;
    const si::Pose pose(x, -.4);
    EXPECT_EQ(si::extentResidual(bracket, pose, {-.0575, side * .0575}, false), 0);
    EXPECT_EQ(si::extentResidual(bracket, pose, {-.0575, side * .0575}, true), 0);
    EXPECT_GT(si::extentResidual(bracket, pose, {-.0575, side * .040}, false), 0);
    EXPECT_GT(si::extentResidual(bracket, pose, {-.0575, side * .075}, true), 0);
    for (bool outer : {false, true}) {
      const Eigen::Vector2d edge(-.0575, side * (outer ? .075 : .040));
      si::Vec5 analytic, numeric;
      si::extentResidual(bracket, pose, edge, outer, &analytic);
      for (int j = 0; j < 5; ++j) {
        auto a = x, b = x; a[j] += 1e-6; b[j] -= 1e-6;
        numeric[j] = (si::extentResidual(bracket, si::Pose(a, -.4), edge, outer) -
          si::extentResidual(bracket, si::Pose(b, -.4), edge, outer)) / 2e-6;
      }
      EXPECT_LT((analytic - numeric).norm() / numeric.norm(), 1e-5);
    }
  }
}
TEST(StepBlockIcp, ExtentBracketsUseAdjacentBackgroundIncludingInvalidPixels)
{
  oc::OrganizedCloud cloud; cloud.width = 1024; cloud.height = 2;
  cloud.x.resize(2048); cloud.y.resize(2048); cloud.z.resize(2048); cloud.valid.resize(2048);
  std::vector<si::Ray> targets;
  for (int col = 99; col <= 103; ++col) {
    const double az = (col - 101) * 2 * M_PI / 1024;
    const double range = col == 99 || col == 103 ? 3.2 : 2.7;
    cloud.x[col] = range * std::cos(az); cloud.y[col] = range * std::sin(az); cloud.valid[col] = 1;
    if (col > 99 && col < 103) {
      auto ray = si::recoverRay({cloud.x[col], cloud.y[col], 0}, .027116);
      ray.index = col; ray.band = 1; targets.push_back(ray);
    }
  }
  EXPECT_EQ(si::extentBrackets(cloud, targets, .2).size(), 2u);
  cloud.valid[99] = 0;
  EXPECT_EQ(si::extentBrackets(cloud, targets, .2).size(), 2u);
  cloud.x[103] = 2.7 * std::cos(4 * M_PI / 1024); cloud.y[103] = 2.7 * std::sin(4 * M_PI / 1024);
  EXPECT_EQ(si::extentBrackets(cloud, targets, .2).size(), 1u);
}
TEST(StepBlockIcp, BracketMidpointUsesActualWidthAndAnalyticJacobian)
{
  si::Vec5 x; x << 2.7, 0, .02, -.01, .1;
  si::ExtentBracket bracket;
  bracket.inner = si::recoverRay({2.64, .05, -.3}, .027116);
  const Eigen::AngleAxisd turn(2 * M_PI / 1024, Eigen::Vector3d::UnitZ());
  bracket.outer = bracket.inner;
  bracket.outer.o = turn * bracket.inner.o; bracket.outer.d = turn * bracket.inner.d;
  bracket.outer.p = bracket.outer.o + bracket.outer.rho * bracket.outer.d;
  bracket.side = 1;
  si::Vec5 analytic, numeric;
  const Eigen::Vector2d edge(-.0575, .0575);
  si::bracketResidual(bracket, si::Pose(x, -.4), edge, &analytic);
  for (int j = 0; j < 5; ++j) {
    auto a = x, b = x; a[j] += 1e-6; b[j] -= 1e-6;
    numeric[j] = (si::bracketResidual(bracket, si::Pose(a, -.4), edge) -
      si::bracketResidual(bracket, si::Pose(b, -.4), edge)) / 2e-6;
  }
  EXPECT_LT((analytic - numeric).norm() / numeric.norm(), 1e-5);
  // Translation sensitivity must halve when the angular bracket width doubles.
  bracket.outer.o = turn * bracket.outer.o; bracket.outer.d = turn * bracket.outer.d;
  bracket.outer.p = bracket.outer.o + bracket.outer.rho * bracket.outer.d;
  si::Vec5 wider;
  si::bracketResidual(bracket, si::Pose(x, -.4), edge, &wider);
  EXPECT_NEAR(wider.head<2>().norm() / analytic.head<2>().norm(), .5, 1e-12);
}
TEST(StepBlockIcp, BracketsRejectFlaggedInternalGapsAndDeduplicate)
{
  oc::OrganizedCloud cloud; cloud.width = 1024; cloud.height = 2;
  cloud.x.resize(2048); cloud.y.resize(2048); cloud.z.resize(2048); cloud.valid.resize(2048);
  std::vector<si::Ray> targets;
  for (int col : {100, 101, 103, 104}) {
    const double az = (col - 102) * 2 * M_PI / 1024;
    cloud.x[col] = 2.7 * std::cos(az); cloud.y[col] = 2.7 * std::sin(az); cloud.valid[col] = 1;
    auto ray = si::recoverRay({cloud.x[col], cloud.y[col], 0}, .027116);
    ray.index = col; ray.band = 1; ray.edge = true; targets.push_back(ray);
  }
  targets.push_back(targets.front());
  const auto brackets = si::extentBrackets(cloud, targets, .2);
  ASSERT_EQ(brackets.size(), 2u);
  EXPECT_EQ(brackets.front().inner.index, 100);
  EXPECT_EQ(brackets.back().inner.index, 104);
}
TEST(StepBlockIcp, FrozenTiltIsExactlyFixed)
{
  auto scene = sample(2.7, 45 * rad, .004, 17, 2 * rad, -2 * rad);
  oc::StepBlockIcpParams params; params.quadrant_mode = "cost"; params.support_tilt_enable = false; params.tilt_mode = "frozen"; params.tilt_process_std_deg = 0;
  oc::TiltPrior prior; prior.mean << .05, -.03;
  for (int i = 0; i < 2; ++i) {
    const auto result = oc::icpStepBlock(scene.cloud, scene.detection, mesh, faces, params, prior);
    EXPECT_TRUE(result.valid) << result.verdict;
    EXPECT_EQ(result.roll, 0); EXPECT_EQ(result.pitch, 0);
    EXPECT_EQ(result.cov.middleRows<2>(2).norm(), 0);
    EXPECT_EQ(result.cov.middleCols<2>(2).norm(), 0);
    EXPECT_EQ(prior.mean.norm(), 0); EXPECT_EQ(prior.cov.norm(), 0);
  }
  params.tilt_mode = "invalid";
  EXPECT_THROW(oc::icpStepBlock(scene.cloud, scene.detection, mesh, faces, params, prior), std::invalid_argument);
}
TEST(StepBlockIcp, MissCostPreventsEscape)
{
  auto s = sample(2.7, 0); s.detection.base_center.y() += .025;
  si::Vec5 init = s.truth; init[1] += .025;
  std::vector<si::Ray> rays;
  for (std::size_t j = 0; j < s.detection.roi_idx.size(); ++j) {
    if (s.detection.roi_band[j] != 1 && s.detection.roi_band[j] != 2) {continue;}
    const int index = s.detection.roi_idx[j];
    auto r = si::recoverRay({s.cloud.x[index], s.cloud.y[index], s.cloud.z[index]}, .027116);
    r.band = s.detection.roi_band[j]; r.edge = s.detection.roi_edge[j]; rays.push_back(r);
  }
  const auto before = si::evaluate(rays, mesh, faces, si::modelEdges(mesh, faces), init, s.z, {});
  const auto r = solve(s); EXPECT_GT(r.n_hit, before.hits); EXPECT_LT(positionError(r, s), .003);
}
TEST(StepBlockIcp, MixedPixelsAndBackground)
{
  auto s = sample(1.8, 45 * rad, .004, 12);
  for (std::size_t j = 0; j < s.detection.roi_idx.size(); j += 5) {
    const int i = s.detection.roi_idx[j];
    auto r = si::recoverRay({s.cloud.x[i], s.cloud.y[i], s.cloud.z[i]}, .027116);
    const auto p = r.p + .02 * r.d; s.cloud.x[i] = p.x(); s.cloud.y[i] = p.y(); s.cloud.z[i] = p.z();
  }
  const int floor_start = static_cast<int>(s.cloud.x.size());
  for (int i = 0; i < 15; ++i) {add(s, {1.8, .003 * i, -.50}, 1, false);}
  const auto r = solve(s); EXPECT_TRUE(r.valid); EXPECT_LT(positionError(r, s), .003);
  for (int i : r.hit_idx) {EXPECT_LT(i, floor_start);}
}
TEST(StepBlockIcp, TapeAndCylinderNeverUsed)
{
  auto s = sample(2.7, 45 * rad); const auto before = solve(s);
  for (int i = 0; i < 20; ++i) {add(s, {2.6 + .001 * i, 0, -.37}, i % 2 ? 3 : 0, false);}
  const auto after = solve(s); EXPECT_LT((before.t - after.t).norm(), 1e-9); EXPECT_NEAR(before.yaw, after.yaw, 1e-9);
  EXPECT_EQ(before.n_hit, after.n_hit);
}
TEST(StepBlockIcp, TiltPriorTracksSlowTilt)
{
  oc::TiltPrior prior;
  for (int frame = -20; frame < 60; ++frame) {
    auto s = sample(1.8, 0, .004, frame + 20, 0, std::max(0, frame) * .02 * rad);
    const auto r = solve(s, &prior); ASSERT_TRUE(r.valid);
    if (frame < 0) {continue;}
    SCOPED_TRACE(::testing::Message() << "frame=" << frame << " pitch_deg=" << r.pitch / rad);
    EXPECT_LT(std::abs(r.pitch - frame * .02 * rad), .6 * rad); EXPECT_LT(std::abs(r.roll), 1.0 * rad);
  }
}
TEST(StepBlockIcp, CovarianceCoverage)
{
  std::array<std::vector<double>, 3> normalized, in_basin, exact_boundary;
  int ambiguous = 0, wrong_basin = 0;
  for (int seed = 0; seed < 300; ++seed) {
    std::mt19937 phase_rng(seed + 719);
    std::uniform_real_distribution<double> phase(-2.7 * M_PI / 1024, 2.7 * M_PI / 1024);
    std::normal_distribution<double> tilt_draw(0, 3 * rad);
    const double roll = tilt_draw(phase_rng), pitch = tilt_draw(phase_rng);
    auto s = sample(2.7, 45 * rad, .0041, seed, roll, pitch, true, true, phase(phase_rng));
    const auto r = solve(s); ASSERT_TRUE(r.valid);
    if (r.ambiguous) {++ambiguous;}
    else {
      const bool wrong = yawError(r, s) >= M_PI / 4;
      wrong_basin += wrong;
      const std::array<double, 3> errors{
        (r.t.x() - s.truth[0]) / std::sqrt(r.cov(0, 0)),
        (r.t.y() - s.truth[1]) / std::sqrt(r.cov(1, 1)),
        std::remainder(r.yaw - s.truth[4], 2 * M_PI) / std::sqrt(r.cov(4, 4))};
      for (int j = 0; j < 3; ++j) {
        normalized[j].push_back(errors[j]);
        if (!wrong) {in_basin[j].push_back(errors[j]);}
      }
    }
    auto boundary = sample(2.7, 45 * rad, .0041, seed);
    const auto b = solve(boundary);
    exact_boundary[0].push_back((b.t.x() - boundary.truth[0]) / std::sqrt(b.cov(0, 0)));
    exact_boundary[1].push_back(b.t.y() / std::sqrt(b.cov(1, 1)));
    exact_boundary[2].push_back(std::remainder(b.yaw - boundary.truth[4], 2 * M_PI) / std::sqrt(b.cov(4, 4)));
  }
  std::cout << "CovarianceCoverage exact_boundary_variances=";
  for (const auto & values : exact_boundary) {std::cout << variance(values) << ' ';}
  std::cout << "\nCovarianceCoverage ambiguous=" << ambiguous << " unflagged_wrong_basin=" << wrong_basin
            << " in_basin_variances=";
  for (const auto & values : in_basin) {std::cout << variance(values) << ' ';}
  std::cout << "\nCovarianceCoverage variances=";
  for (const auto & values : normalized) {const double v = variance(values); std::cout << v << ' '; EXPECT_GE(v, .6); EXPECT_LE(v, 1.6);} std::cout << '\n';
}
TEST(StepBlockIcp, AmbiguousWhenUpperMissing)
{
  auto s = sample(2.7, 45 * rad);
  for (auto & band : s.detection.roi_band) {if (band == 2) {band = 0;}}
  const auto r = solve(s); EXPECT_TRUE(r.valid); EXPECT_TRUE(r.ambiguous); EXPECT_GE(r.cov(4, 4), std::pow(45 * rad, 2));
}
TEST(StepBlockIcp, RuntimeBudget)
{
  auto s = sample(1.8, 45 * rad, .004);
  std::vector<int> candidates;
  std::vector<uint8_t> bands, edge_flags;
  for (std::size_t j = 0; j < s.detection.roi_idx.size(); ++j) {
    if (s.detection.roi_band[j] == 1 || s.detection.roi_band[j] == 2) {
      candidates.push_back(s.detection.roi_idx[j]); bands.push_back(s.detection.roi_band[j]);
      edge_flags.push_back(s.detection.roi_edge[j]);
    }
  }
  ASSERT_FALSE(candidates.empty());
  s.detection.roi_idx.clear(); s.detection.roi_band.clear(); s.detection.roi_edge.clear();
  for (std::size_t i = 0; i < 200; ++i) {
    const auto j = i % candidates.size();
    s.detection.roi_idx.push_back(candidates[j]); s.detection.roi_band.push_back(bands[j]);
    s.detection.roi_edge.push_back(edge_flags[j]);
  }
  std::vector<double> us; for (int i = 0; i < 100; ++i) {us.push_back(solve(s).us);}
  const double mean = std::accumulate(us.begin(), us.end(), 0.0) / us.size(), p95 = oc::stepBlockPercentile(us, .95);
  std::cout << "RuntimeBudget points=200 quadrants=4 proposal_starts=8 refinement_starts=4 mean_us=" << mean << " p95_us=" << p95 << '\n';
  // Real bags retain a 3 ms mean requirement. This 200-point, 8+4-start
  // synthetic worst case has a separate 4 ms mean / 6 ms p95 budget.
  EXPECT_LE(mean, 4000); EXPECT_LE(p95, 6000);
}
TEST(StepBlockIcp, OptionalDiagnosticsPreserveFit)
{
  auto s = sample(2.0, 40 * rad, .004, 7);
  oc::StepBlockIcpParams params; params.quadrant_mode = "cost"; params.support_tilt_enable = false;
  oc::TiltPrior plain_prior, diagnostic_prior;
  const auto plain = oc::icpStepBlock(s.cloud, s.detection, mesh, faces, params, plain_prior);
  params.collect_diagnostics = true; params.collect_yaw_profile = true;
  const auto diagnostic = oc::icpStepBlock(s.cloud, s.detection, mesh, faces, params, diagnostic_prior);
  EXPECT_EQ(plain.valid, diagnostic.valid);
  EXPECT_DOUBLE_EQ(plain.yaw, diagnostic.yaw);
  EXPECT_TRUE(plain.t.isApprox(diagnostic.t, 0));
  EXPECT_TRUE(plain.cov.isApprox(diagnostic.cov, 0));
  EXPECT_TRUE(plain.bracket_diagnostics.empty());
  EXPECT_FALSE(diagnostic.bracket_diagnostics.empty());
  EXPECT_EQ(diagnostic.yaw_profile.size(), 121u);
  EXPECT_NEAR(diagnostic.yaw_profile[60].cost, diagnostic.cost, 1e-9);
  for (const auto & point : diagnostic.yaw_profile) {
    EXPECT_NEAR(point.face_ls_cost, point.range_propagated_cost, 1e-9);
  }
  EXPECT_NEAR(diagnostic.yaw_posterior_std_deg, std::sqrt(diagnostic.cov(4, 4)) / rad, 1e-9);
  for (double correlation : diagnostic.yaw_correlations) {EXPECT_LE(std::abs(correlation), 1.0 + 1e-12);}
  const auto hits = std::count_if(diagnostic.face_diagnostics.begin(), diagnostic.face_diagnostics.end(),
    [](const oc::StepBlockFaceDiagnostic & d) {return d.hit;});
  EXPECT_EQ(hits, diagnostic.n_hit);
}

TEST(StepBlockIcp, ThreadCountDoesNotChangeTheResult)
{
  for (double yaw : {0.0, 20.0, 45.0}) {
    const auto scene = sample(1.5, yaw * rad, .004, 3);
    oc::StepBlockIcpParams params; params.quadrant_mode = "cost"; params.collect_diagnostics = true;
    oc::TiltPrior serial_tilt;
    const auto serial = oc::icpStepBlock(scene.cloud, scene.detection, mesh, faces, params, serial_tilt);
    ASSERT_EQ(serial.diagnostics.hypotheses.size(), 12u);
    for (int threads : {2, 3, 4, 9}) {
      params.threads = threads; oc::TiltPrior tilt;
      const auto r = oc::icpStepBlock(scene.cloud, scene.detection, mesh, faces, params, tilt);
      EXPECT_EQ(r.verdict, serial.verdict); EXPECT_EQ(r.k, serial.k); EXPECT_EQ(r.iterations, serial.iterations);
      EXPECT_EQ(r.t, serial.t); EXPECT_EQ(r.roll, serial.roll); EXPECT_EQ(r.pitch, serial.pitch); EXPECT_EQ(r.yaw, serial.yaw);
      EXPECT_EQ(r.cost, serial.cost); EXPECT_EQ(r.cost_margin, serial.cost_margin); EXPECT_EQ(r.cov, serial.cov);
      EXPECT_EQ(r.hit_idx, serial.hit_idx); EXPECT_EQ(tilt.mean, serial_tilt.mean); EXPECT_EQ(tilt.cov, serial_tilt.cov);
      EXPECT_EQ(r.diagnostics.rejected_trials, serial.diagnostics.rejected_trials);
      ASSERT_EQ(r.diagnostics.hypotheses.size(), 12u);
      for (std::size_t i = 0; i < 12; ++i) {
        const auto & a = r.diagnostics.hypotheses[i]; const auto & b = serial.diagnostics.hypotheses[i];
        EXPECT_EQ(a.k, b.k); EXPECT_EQ(a.rescue_deg, b.rescue_deg); EXPECT_EQ(a.final_cost, b.final_cost);
      }
    }
  }
}
TEST(StepBlockIcp, ThreadsThatCannotStartDoNotChangeTheResult)
{
  const auto scene = sample(1.5, 20 * rad, .004, 3);
  oc::StepBlockIcpParams params; params.quadrant_mode = "cost";
  oc::TiltPrior serial_tilt, tilt;
  const auto serial = oc::icpStepBlock(scene.cloud, scene.detection, mesh, faces, params, serial_tilt);
  EXPECT_FALSE(serial.threads_missing);
  // This process may start no further thread (the limit is per process; root is exempt).
  rlimit before; ASSERT_EQ(getrlimit(RLIMIT_NPROC, &before), 0);
  rlimit none = before; none.rlim_cur = 0; ASSERT_EQ(setrlimit(RLIMIT_NPROC, &none), 0);
  EXPECT_THROW(std::thread([] {}).join(), std::system_error);
  params.threads = 4;
  const auto r = oc::icpStepBlock(scene.cloud, scene.detection, mesh, faces, params, tilt);
  ASSERT_EQ(setrlimit(RLIMIT_NPROC, &before), 0);
  EXPECT_TRUE(r.threads_missing);
  EXPECT_EQ(r.verdict, serial.verdict); EXPECT_EQ(r.k, serial.k); EXPECT_EQ(r.iterations, serial.iterations);
  EXPECT_EQ(r.t, serial.t); EXPECT_EQ(r.roll, serial.roll); EXPECT_EQ(r.pitch, serial.pitch); EXPECT_EQ(r.yaw, serial.yaw);
  EXPECT_EQ(r.cost, serial.cost); EXPECT_EQ(r.cost_margin, serial.cost_margin); EXPECT_EQ(r.cov, serial.cov);
  EXPECT_EQ(r.hit_idx, serial.hit_idx); EXPECT_EQ(tilt.mean, serial_tilt.mean); EXPECT_EQ(tilt.cov, serial_tilt.cov);
}
TEST(StepBlockIcp, ThrowingJobIsReportedAfterAllThreadsAreJoined)
{
  for (int threads : {1, 2, 4}) {
    std::array<int, 4> ran{};
    try {
      si::parallelFor(4, threads, [&](int i) {ran[i] = 1; if (i > 0) {throw std::runtime_error(std::to_string(i));}});
      ADD_FAILURE() << "no exception";
    } catch (const std::runtime_error & e) {EXPECT_STREQ(e.what(), "1");}
    EXPECT_EQ(ran, (std::array<int, 4>{1, 1, 1, 1}));
  }
}
TEST(StepBlockIcp, SyntheticBracketTruthLiesInsideObservedRays)
{
  for (double range : {1.8, 2.0, 2.7}) {
    std::array<double, 2> sum{}, sum2{};
    std::array<int, 2> count{};
    for (int seed = 1; seed <= 100; ++seed) {
      auto s = sample(range, 40 * rad, 0, seed);
      std::vector<si::Ray> rays;
      for (std::size_t j = 0; j < s.detection.roi_idx.size(); ++j) {
        const int band = s.detection.roi_band[j], index = s.detection.roi_idx[j];
        if (band != 1 && band != 2) {continue;}
        auto ray = si::recoverRay({s.cloud.x[index], s.cloud.y[index], s.cloud.z[index]}, .027116);
        ray.index = index; ray.band = band; rays.push_back(ray);
      }
      const auto brackets = si::extentBrackets(s.cloud, rays, .2);
      std::vector<oc::StepBlockBracketDiagnostic> diagnostics;
      si::evaluate(rays, mesh, faces, si::modelEdges(mesh, faces), s.truth, s.z,
        {}, 1, 1, &brackets, nullptr, &diagnostics, &s.cloud);
      for (const auto & d : diagnostics) {
        const double columns = d.residual_mm / d.sigma_mm / std::sqrt(12.0);
        const auto bracket = std::find_if(brackets.begin(), brackets.end(), [&](const si::ExtentBracket & b) {
          return b.inner.index / s.cloud.width == d.row && b.inner.band == d.band && b.side == d.side;
        });
        ASSERT_NE(bracket, brackets.end());
        const auto edge = si::modelEdges(mesh, faces)[d.band - 1][d.edge_id];
        for (bool outer : {false, true}) {
          EXPECT_NEAR(si::extentResidual(*bracket, si::Pose(s.truth, s.z), edge, outer), 0, 1e-4);
        }
        const int side = d.side > 0 ? 1 : 0;
        sum[side] += columns; sum2[side] += columns * columns; ++count[side];
      }
      // The observed-background path must recover the same rays as synthesis.
      for (const auto & bracket : brackets) {
        const int index = bracket.outer.index;
        const Eigen::Vector3d point = bracket.outer.o + 5 * bracket.outer.d;
        s.cloud.x[index] = point.x(); s.cloud.y[index] = point.y(); s.cloud.z[index] = point.z();
        s.cloud.valid[index] = 1;
      }
      const auto observed = si::extentBrackets(s.cloud, rays, .2);
      std::vector<oc::StepBlockBracketDiagnostic> observed_diagnostics;
      si::evaluate(rays, mesh, faces, si::modelEdges(mesh, faces), s.truth, s.z,
        {}, 1, 1, &observed, nullptr, &observed_diagnostics, &s.cloud);
      ASSERT_EQ(observed_diagnostics.size(), diagnostics.size());
      for (std::size_t j = 0; j < diagnostics.size(); ++j) {
        EXPECT_TRUE(observed_diagnostics[j].outer_valid);
        EXPECT_NEAR(observed_diagnostics[j].residual_mm, diagnostics[j].residual_mm, .01);
      }
    }
    for (int side = 0; side < 2; ++side) {
      ASSERT_GT(count[side], 0);
      const double mean = sum[side] / count[side];
      std::cout << "synthetic_bracket range=" << range << " side=" << (side ? 1 : -1)
                << " n=" << count[side] << " mean_columns=" << mean
                << " std_columns=" << std::sqrt(sum2[side] / count[side] - mean * mean) << '\n';
      EXPECT_LT(std::abs(mean), .1);
    }
  }
}
}  // namespace
