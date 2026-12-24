#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <iostream>
#include <numeric>
#include <vector>

#include "ouster_cluster/step_block_detect.hpp"

namespace
{
namespace oc = ouster_cluster;
constexpr double pi = 3.14159265358979323846;
constexpr double infinity = std::numeric_limits<double>::infinity();
struct Target
{
  double x, y, yaw;
  double bottom = -0.40;
  double upper_height = 0.08;
  double strip_deg = 0, strip_dark_deg = 0;   // dark strips on the reflective band: one every strip_deg, this wide
};

// Slab intersection in the box's own frame, including its horizontal faces.
double boxHit(const Eigen::Vector3d & ray, double x, double y, double yaw,
  double side, double bottom, double height)
{
  const double c = std::cos(yaw), s = std::sin(yaw);
  const Eigen::Vector3d origin(-x * c - y * s, x * s - y * c, -bottom);
  const Eigen::Vector3d d(ray.x() * c + ray.y() * s,
    -ray.x() * s + ray.y() * c, ray.z());
  const Eigen::Vector3d lo(-side / 2, -side / 2, 0), hi(side / 2, side / 2, height);
  double near = 0, far = infinity;
  for (int axis = 0; axis < 3; ++axis) {
    if (std::abs(d[axis]) < 1e-12) {
      if (origin[axis] < lo[axis] || origin[axis] > hi[axis]) {return infinity;}
    } else {
      double a = (lo[axis] - origin[axis]) / d[axis];
      double b = (hi[axis] - origin[axis]) / d[axis];
      if (a > b) {std::swap(a, b);}
      near = std::max(near, a); far = std::min(far, b);
      if (near > far) {return infinity;}
    }
  }
  return near > 0 ? near : infinity;
}

double cylinderHit(const Eigen::Vector3d & ray, const Target & target)
{
  constexpr double radius = 0.165 / 2;
  const double a = ray.x() * ray.x() + ray.y() * ray.y();
  const double b = -2 * (ray.x() * target.x + ray.y() * target.y);
  const double c = target.x * target.x + target.y * target.y - radius * radius;
  double hit = infinity;
  const double discriminant = b * b - 4 * a * c;
  if (discriminant >= 0) {
    for (double sign : {-1.0, 1.0}) {
      const double t = (-b + sign * std::sqrt(discriminant)) / (2 * a);
      if (t > 0 && t * ray.z() >= target.bottom && t * ray.z() <= target.bottom + 0.05) {
        hit = std::min(hit, t);
      }
    }
  }
  if (std::abs(ray.z()) > 1e-12) {
    for (double z : {target.bottom, target.bottom + 0.05}) {
      const double t = z / ray.z();
      if (t > 0 && std::hypot(t * ray.x() - target.x, t * ray.y() - target.y) <= radius) {
        hit = std::min(hit, t);
      }
    }
  }
  return hit;
}

oc::OrganizedCloud sample(const std::vector<Target> & targets,
  bool floor = true, bool ceiling = false, bool wall = true, bool decoy = false)
{
  oc::OrganizedCloud cloud;
  cloud.width = 1024; cloud.height = 128;
  const std::size_t n = cloud.width * cloud.height;
  cloud.x.resize(n); cloud.y.resize(n); cloud.z.resize(n);
  cloud.refl.resize(n); cloud.range.resize(n); cloud.valid.resize(n);
  for (int row = 0; row < cloud.height; ++row) {
    const double altitude = -pi / 4 + row * (pi / 2) / 127;
    for (int col = 0; col < cloud.width; ++col) {
      const std::size_t i = row * cloud.width + col;
      const double azimuth = col * 2 * pi / cloud.width;
      const Eigen::Vector3d ray(std::cos(altitude) * std::cos(azimuth),
        std::cos(altitude) * std::sin(azimuth), std::sin(altitude));
      double nearest = wall ? 5.0 : infinity, refl = 30;
      const auto consider = [&nearest, &refl](double hit, double reflectivity) {
          if (hit > 0 && hit < nearest) {nearest = hit; refl = reflectivity;}
        };
      if (floor && ray.z() < 0) {consider(-0.75 / ray.z(), 30);}
      if (ceiling && ray.z() > 0) {consider(2.1 / ray.z(), 30);}
      for (const auto & t : targets) {
        const double band = cylinderHit(ray, t);
        const double around = std::atan2(band * ray.y() - t.y, band * ray.x() - t.x) * 180 / pi + 720;
        consider(band, t.strip_deg > 0 && std::isfinite(band) && std::fmod(around, t.strip_deg) < t.strip_dark_deg ? 40 : 200);
        consider(boxHit(ray, t.x, t.y, t.yaw, 0.115, t.bottom + 0.05, 0.10), 45);
        if (t.upper_height > 0) {
          consider(boxHit(ray, t.x + 0.027 * std::cos(t.yaw),
            t.y + 0.027 * std::sin(t.yaw), t.yaw, 0.060,
            t.bottom + 0.15, t.upper_height), 45);
        }
      }
      if (!std::isfinite(nearest)) {continue;}
      // Same deterministic +/-2 mm sequence as test_box_fit, applied radially.
      nearest += (static_cast<int>((i * 7) % 5) - 2) * 0.001;
      cloud.x[i] = static_cast<float>(nearest * ray.x());
      cloud.y[i] = static_cast<float>(nearest * ray.y());
      cloud.z[i] = static_cast<float>(nearest * ray.z());
      cloud.range[i] = static_cast<float>(nearest);
      cloud.refl[i] = static_cast<float>(refl); cloud.valid[i] = 1;
    }
  }
  if (decoy) {
    // Three adjacent same-ring returns from a separate retroreflective blob.
    for (int col = 100; col < 103; ++col) {
      const std::size_t i = 54 * cloud.width + col;
      const double altitude = -pi / 4 + 54 * (pi / 2) / 127;
      const double azimuth = col * 2 * pi / cloud.width;
      cloud.x[i] = static_cast<float>(1.4 * std::cos(altitude) * std::cos(azimuth));
      cloud.y[i] = static_cast<float>(1.4 * std::cos(altitude) * std::sin(azimuth));
      cloud.z[i] = static_cast<float>(1.4 * std::sin(altitude));
      cloud.range[i] = 1.4f; cloud.refl[i] = 200; cloud.valid[i] = 1;
    }
  }
  return cloud;
}


// Overlay a separate dark box using the same rays and radial noise as sample().
// Its three reflective pixels lie on the front face in the bottom 5 cm.
void addDarkBoxDecoy(oc::OrganizedCloud & cloud)
{
  for (int row = 0; row < cloud.height; ++row) {
    const double altitude = -pi / 4 + row * (pi / 2) / 127;
    for (int col = 0; col < cloud.width; ++col) {
      const std::size_t i = row * cloud.width + col;
      const double azimuth = col * 2 * pi / cloud.width;
      const Eigen::Vector3d ray(std::cos(altitude) * std::cos(azimuth),
        std::cos(altitude) * std::sin(azimuth), std::sin(altitude));
      double hit = boxHit(ray, 0.47, 0.19, 0, 0.24, 0, 0.35);
      if (!std::isfinite(hit) || (cloud.valid[i] && hit >= cloud.range[i])) {continue;}
      hit += (static_cast<int>((i * 7) % 5) - 2) * 0.001;
      cloud.x[i] = static_cast<float>(hit * ray.x());
      cloud.y[i] = static_cast<float>(hit * ray.y());
      cloud.z[i] = static_cast<float>(hit * ray.z());
      cloud.range[i] = static_cast<float>(hit);
      cloud.refl[i] = row == 64 && col >= 62 && col <= 64 ? 200 : 7;
      cloud.valid[i] = 1;
    }
  }
}

Target targetAt(double range, double yaw = pi / 6)
{
  const double bearing = -pi / 9;
  return {range * std::cos(bearing), range * std::sin(bearing), yaw};
}

double angleError(double a, double b)
{
  return std::abs(std::remainder(a - b, 2 * pi));
}

TEST(StepBlockDetect, RecoversPoseAcrossRangesYawsAndKeyQuadrants)
{
  for (double range : {1.8, 2.7}) {
    for (double degrees : {0.0, 30.0, 45.0}) {
      for (int k = 0; k < 4; ++k) {
        SCOPED_TRACE(::testing::Message() << "range=" << range << " yaw=" << degrees << " k=" << k);
        const auto target = targetAt(range, degrees * pi / 180 + k * pi / 2);
        const auto result = oc::detectStepBlock(sample({target}));
        ASSERT_TRUE(result.valid) << result.verdict;
        // Face-on lateral position comes from silhouette columns: 2pi/1024 * 2.7
        // is 16.5 mm per column, hence approximately +/-8 mm quantization.
        const double centre_error = (result.base_center -
          Eigen::Vector3d(target.x, target.y, target.bottom)).norm();
        if (range == 1.8 && degrees == 0.0 && k == 3) {
          // No horizontal-face pin: height is limited to half a ring gap.
          EXPECT_TRUE(result.zbase_coarse);
          EXPECT_LT((result.cl - Eigen::Vector2d(target.x, target.y)).norm(), 0.006);
          EXPECT_LE(std::abs(result.base_center.z() - target.bottom), 0.0061 * range);
        } else {
          EXPECT_LT(centre_error, range == 2.7 && degrees == 0.0 ? 0.010 : 0.006) << result.candidate_verdicts;
        }
        // At 2.7 m, the face-on 10-column face limits yaw to column quantization.
        const double heading_tolerance = range == 2.7 && degrees == 0.0 ? 4.0 : 3.0;
        const double heading_error = angleError(result.yaw_h, target.yaw) * 180 / pi;
        EXPECT_LT(heading_error, heading_tolerance);
        std::cout << "pose range=" << range << " yaw=" << degrees << " k=" << k
                  << " centre_mm=" << centre_error * 1000
                  << " heading_deg=" << heading_error << " coarse=" << result.zbase_coarse << '\n';
        // k is relative to canonical fitted yaw; at 0/90 degrees noise can
        // cross the canonical boundary, so compare the physical key axis.
        const int expected_k = (static_cast<int>(std::lround((target.yaw - result.yaw) / (pi / 2))) % 4 + 4) % 4;
        EXPECT_EQ(result.k, expected_k);
      }
    }
  }
}

TEST(StepBlockDetect, RejectsDecoyWithoutStructure)
{
  const auto target = targetAt(1.8);
  const auto result = oc::detectStepBlock(sample({target}, true, false, true, true));
  ASSERT_TRUE(result.valid) << result.verdict;
  EXPECT_LT((result.cl - Eigen::Vector2d(target.x, target.y)).norm(), 0.006);
  EXPECT_GE(result.evaluated_candidates, 2);
  EXPECT_FALSE(oc::detectStepBlock(sample({}, true, false, true, true)).valid);

  auto with_box = sample({target});
  addDarkBoxDecoy(with_box);
  oc::StepBlockParams params; params.edge_mode = 0;  // Bag-replay configuration.
  const auto detected = oc::detectStepBlock(with_box, params);
  ASSERT_TRUE(detected.valid) << detected.verdict;
  EXPECT_LT((detected.base_center -
    Eigen::Vector3d(target.x, target.y, target.bottom)).norm(), 0.006);
  EXPECT_GE(detected.evaluated_candidates, 2);

  auto only_box = sample({});
  addDarkBoxDecoy(only_box);
  const auto rejected = oc::detectStepBlock(only_box, params);
  EXPECT_FALSE(rejected.valid);
  EXPECT_GE(rejected.evaluated_candidates, 1);
  EXPECT_NE(rejected.verdict.find("width"), std::string::npos) << rejected.verdict;
}

TEST(StepBlockDetect, RanksByFitRmsThenAboveCountWithinOneMillimetre)
{
  auto dense_target = targetAt(1.8);
  // Keep horizontal-face returns out of the unperturbed fit for the RMS tie.
  dense_target.bottom += 0.4 * 0.0122 * 1.8;
  auto sparse_target = targetAt(2.7);
  sparse_target.y = -sparse_target.y;
  oc::StepBlockParams params; params.edge_mode = 0;
  const auto sparse_cloud = sample({sparse_target});
  const auto sparse = oc::detectStepBlock(sparse_cloud, params);
  ASSERT_TRUE(sparse.valid) << sparse.verdict;
  for (double noise : {0.0, 0.008}) {
    SCOPED_TRACE(::testing::Message() << "extra radial noise=" << noise);
    auto dense_cloud = sample({dense_target});
    for (std::size_t i = 0; i < dense_cloud.valid.size(); ++i) {
      if (!dense_cloud.valid[i] || dense_cloud.refl[i] != 45 ||
        std::hypot(dense_cloud.x[i] - dense_target.x,
        dense_cloud.y[i] - dense_target.y) > 0.15) {continue;}
      const double delta = noise * (static_cast<int>((i * 11) % 5) - 2) / 2;
      const double scale = (dense_cloud.range[i] + delta) / dense_cloud.range[i];
      dense_cloud.x[i] *= scale; dense_cloud.y[i] *= scale; dense_cloud.z[i] *= scale;
      dense_cloud.range[i] += delta;
    }
    const auto dense = oc::detectStepBlock(dense_cloud, params);
    ASSERT_TRUE(dense.valid) << dense.verdict;
    ASSERT_GT(dense.above_count, sparse.above_count);
    if (noise == 0) {ASSERT_LT(std::abs(dense.rms - sparse.rms), 0.001);}
    else {ASSERT_GT(dense.rms - sparse.rms, 0.001);}
    // Nearest-hit merge preserves the same ray grid and physically separate objects.
    auto combined = dense_cloud;
    for (std::size_t i = 0; i < combined.valid.size(); ++i) {
      if (!sparse_cloud.valid[i] ||
        (combined.valid[i] && combined.range[i] <= sparse_cloud.range[i])) {continue;}
      combined.x[i] = sparse_cloud.x[i]; combined.y[i] = sparse_cloud.y[i];
      combined.z[i] = sparse_cloud.z[i]; combined.range[i] = sparse_cloud.range[i];
      combined.refl[i] = sparse_cloud.refl[i]; combined.valid[i] = 1;
    }
    const auto winner = oc::detectStepBlock(combined, params);
    ASSERT_TRUE(winner.valid) << winner.verdict;
    EXPECT_GE(winner.evaluated_candidates, 2);
    const auto & expected = noise == 0 ? dense : sparse;
    EXPECT_LT((winner.cl - expected.cl).norm(), 0.001);
  }
}

TEST(StepBlockDetect, CeilingDoesNotChangeBands)
{
  const auto target = targetAt(2.7);
  const auto plain = oc::detectStepBlock(sample({target}));
  const auto ceiling = oc::detectStepBlock(sample({target}, true, true));
  ASSERT_TRUE(plain.valid) << plain.verdict;
  ASSERT_TRUE(ceiling.valid) << ceiling.verdict;
  EXPECT_EQ(plain.lower_count, ceiling.lower_count);
  EXPECT_EQ(plain.upper_count, ceiling.upper_count);
  for (const auto & p : ceiling.lower) {EXPECT_LT(p.z, 0);}
  for (const auto & p : ceiling.upper) {EXPECT_LT(p.z, 0);}
}

TEST(StepBlockDetect, BaseTopAcrossTwoRingPhases)
{
  for (double range : {1.8, 2.7}) {
    for (double phase : {0.0, 0.2, 0.4, 0.6, 0.8}) {
      SCOPED_TRACE(::testing::Message() << "range=" << range << " phase=" << phase);
      auto target = targetAt(range); target.bottom += phase * 0.0122 * range;
      const auto result = oc::detectStepBlock(sample({target}));
      ASSERT_TRUE(result.valid) << result.verdict;
      const double error = result.zbase - (target.bottom + 0.05);
      std::cout << "zbase range=" << range << " phase=" << phase
                << " error_mm=" << error * 1000.0 << " pinned=" << result.zbase_pinned
                << " coarse=" << result.zbase_coarse << '\n';
      EXPECT_EQ(result.zbase_coarse, !result.zbase_pinned);
      EXPECT_LE(std::abs(error), result.zbase_pinned ? 0.006 : 0.0061 * range);
    }
  }
}


TEST(StepBlockDetect, PinsBaseTopFromLowerHorizontalFace)
{
  auto target = targetAt(1.8);
  // Ring 52 intersects the lower top at the target centre's horizontal range.
  const double altitude = -pi / 4 + 52 * (pi / 2) / 127;
  target.bottom = 1.8 * std::tan(altitude) - 0.15;
  const auto result = oc::detectStepBlock(sample({target}));
  ASSERT_TRUE(result.valid) << result.verdict;
  EXPECT_TRUE(result.zbase_pinned);
  EXPECT_LT(std::abs(result.zbase - (target.bottom + 0.05)), 0.003);
}

TEST(StepBlockDetect, WidthRatioIsViewInvariant)
{
  for (double yaw : {0.0, pi / 4}) {
    SCOPED_TRACE(::testing::Message() << "yaw=" << yaw);
    const auto result = oc::detectStepBlock(sample({targetAt(1.8, yaw)}));
    ASSERT_TRUE(result.valid) << result.verdict;
    EXPECT_GE(result.width_ratio, 0.35);
    EXPECT_LE(result.width_ratio, 0.75);
  }
}

TEST(StepBlockDetect, SparseUpperRetainsSilhouetteWidth)
{
  const auto result = oc::detectStepBlock(sample({targetAt(2.7, pi / 4)}));
  ASSERT_TRUE(result.valid) << result.verdict;
  EXPECT_LT(result.upper_count, 25u);
  EXPECT_GE(result.width_ratio, 0.40);
  std::cout << "sparse upper_count=" << result.upper_count
            << " corrected_width_ratio=" << result.width_ratio << '\n';
}

TEST(StepBlockDetect, BaseTopFallsBackWithoutUpperBlock)
{
  for (double range : {1.8, 2.7}) {
    SCOPED_TRACE(::testing::Message() << "range=" << range);
    auto target = targetAt(range); target.upper_height = 0;
    const auto result = oc::detectStepBlock(sample({target}));
    EXPECT_FALSE(result.valid);
    EXPECT_TRUE(std::isfinite(result.zbase));
    // Tape fallback also carries the sampler's +/-2 mm radial noise.
    EXPECT_TRUE(result.zbase_coarse);
    EXPECT_LT(std::abs(result.zbase - (target.bottom + 0.05)), 0.5 * 0.0122 * range + 0.002);
  }
}

TEST(StepBlockDetect, SameRingJumpAndSnapPreserveDirection)
{
  oc::OrganizedCloud cloud;
  cloud.width = 16; cloud.height = 2;
  cloud.x.resize(32); cloud.y.resize(32); cloud.z.assign(32, 0);
  cloud.range.assign(32, 1); cloud.refl.assign(32, 45); cloud.valid.assign(32, 1);
  // One abrupt 30 cm jump; the return to 1 m is a gradual ramp under tau.
  const std::vector<float> ranges = {1, 1, 1, 1.3f, 1.26f, 1.22f, 1.18f,
    1.14f, 1.10f, 1.06f, 1.02f, 1, 1, 1, 1, 1};
  for (std::size_t i = 0; i < 32; ++i) {
    if (i < ranges.size()) {cloud.range[i] = ranges[i];}
    cloud.x[i] = cloud.range[i] * 0.6f; cloud.y[i] = cloud.range[i] * 0.8f;
  }
  const auto edges = oc::stepBlockEdges(cloud, 0.05);
  EXPECT_EQ(std::accumulate(edges.begin(), edges.end(), 0), 2);
  EXPECT_EQ(edges[2], 1); EXPECT_EQ(edges[3], 1);
  oc::StepBlockParams params;
  const auto snapped = oc::stepBlockPoint(cloud, 3, edges, params);
  EXPECT_NEAR(std::hypot(snapped.x, snapped.y), 1, 1e-6);
  EXPECT_NEAR(snapped.x, 0.6, 1e-6); EXPECT_NEAR(snapped.y, 0.8, 1e-6);
  EXPECT_FLOAT_EQ(cloud.range[3], 1.3f);
  params.edge_mode = 0;
  EXPECT_NEAR(oc::stepBlockPoint(cloud, 3, edges, params).x, 1.3 * 0.6, 1e-6);
}

TEST(StepBlockDetect, DropModeRemovesFlaggedBandPoints)
{
  const auto cloud = sample({targetAt(1.8)});
  oc::StepBlockParams keep; keep.edge_mode = 0;
  oc::StepBlockParams drop; drop.edge_mode = 1;
  const auto kept = oc::detectStepBlock(cloud, keep);
  const auto dropped = oc::detectStepBlock(cloud, drop);
  ASSERT_GT(kept.lower_count + kept.upper_count, 0u);
  EXPECT_LT(dropped.lower_count + dropped.upper_count, kept.lower_count + kept.upper_count);
  const auto flags = oc::stepBlockEdges(cloud, drop.edge_tau);
  for (const auto * band : {&dropped.lower, &dropped.upper}) {
    for (const auto & p : *band) {
      bool found = false;
      for (std::size_t i = 0; i < cloud.valid.size(); ++i) {
        if (cloud.valid[i] && cloud.x[i] == p.x && cloud.y[i] == p.y && cloud.z[i] == p.z) {
          EXPECT_EQ(flags[i], 0); found = true; break;
        }
      }
      EXPECT_TRUE(found);
    }
  }
}

TEST(StepBlockDetect, PriorFirstEvaluatesOnlyNearbyTarget)
{
  const auto target = targetAt(1.8);
  const auto prior = oc::detectStepBlock(sample({target}));
  ASSERT_TRUE(prior.valid) << prior.verdict;
  auto second = target; second.y += 1.0;
  const auto result = oc::detectStepBlock(sample({target, second}), {}, &prior);
  ASSERT_TRUE(result.valid) << result.verdict;
  EXPECT_LT((result.cl - prior.cl).norm(), 0.001);
  EXPECT_EQ(result.evaluated_candidates, 1);
}

TEST(StepBlockDetect, MultiTargetKeepsEachTargetOnItsOwnTrack)
{
  const auto first = targetAt(1.8);
  auto second = first; second.y += 1.0;
  const auto cloud = sample({first, second});
  // No tracks yet: both targets come back valid, matched to nothing.
  std::vector<oc::StepBlockResult> found;
  for (const auto & r : oc::detectStepBlocks(cloud, {}, {})) {
    EXPECT_EQ(r.track_index, -1);
    if (r.valid) {found.push_back(r);}
  }
  ASSERT_EQ(found.size(), 2u);
  EXPECT_GT((found[0].cl - found[1].cl).norm(), 0.9);
  // With one track per target, every valid candidate is matched to the track at its own position.
  std::vector<oc::StepBlockZbaseLock> locks(2);
  std::vector<oc::StepBlockTrackRef> tracks(2);
  for (int i = 0; i < 2; ++i) {tracks[i].xy = found[i].cl; tracks[i].prior = &found[i]; tracks[i].lock = &locks[i];}
  oc::StepBlockResult summary;
  int matched[2] = {0, 0};
  for (const auto & r : oc::detectStepBlocks(cloud, {}, tracks, &summary)) {
    if (!r.valid) {continue;}
    ASSERT_GE(r.track_index, 0);
    EXPECT_LT((r.cl - found[r.track_index].cl).norm(), 0.001);
    EXPECT_TRUE(r.warm_started);
    ++matched[r.track_index];
  }
  EXPECT_EQ(matched[0], 1);
  EXPECT_EQ(matched[1], 1);
  EXPECT_TRUE(summary.valid);
  EXPECT_EQ(summary.evaluated_candidates, 2);
}

TEST(StepBlockDetect, WarmStartMatchesColdSolution)
{
  const auto cloud = sample({targetAt(2.7)});
  const auto cold = oc::detectStepBlock(cloud);
  ASSERT_TRUE(cold.valid) << cold.verdict;
  const auto warm = oc::detectStepBlock(cloud, {}, &cold);
  ASSERT_TRUE(warm.valid) << warm.verdict;
  EXPECT_TRUE(warm.warm_started);
  EXPECT_LT((warm.cl - cold.cl).norm(), 0.001);
  EXPECT_LT((warm.cu - cold.cu).norm(), 0.001);
  EXPECT_LT(angleError(warm.yaw_h, cold.yaw_h), 0.5 * pi / 180);
}

TEST(StepBlockDetect, SparseOrMissingUpperIsRejected)
{
  EXPECT_FALSE(oc::detectStepBlock(sample({targetAt(4.0)})).valid);
  auto truncated = targetAt(1.8); truncated.upper_height = 0;
  EXPECT_FALSE(oc::detectStepBlock(sample({truncated})).valid);
  EXPECT_FALSE(oc::detectStepBlock(oc::OrganizedCloud{}).valid);
}
TEST(StepBlockDetect, TapeRangeBiasDoesNotMoveStructuralPose)
{
  for (double range : {1.8, 2.7}) {
    const auto cloud = sample({targetAt(range)});
    const auto baseline = oc::detectStepBlock(cloud);
    ASSERT_TRUE(baseline.valid) << baseline.verdict;
    EXPECT_FALSE(baseline.zbase_coarse);
    for (bool jitter : {false, true}) {
      auto biased = cloud;
      for (std::size_t i = 0; i < biased.valid.size(); ++i) {
        if (!biased.valid[i] || biased.refl[i] < 150) {continue;}
        const double delta = 0.020 + (jitter ?
          0.015 * (static_cast<int>((i * 17) % 101) - 50) / 50.0 : 0.0);
        const double scale = (biased.range[i] + delta) / biased.range[i];
        biased.x[i] *= scale; biased.y[i] *= scale; biased.z[i] *= scale;
        biased.range[i] += delta;
      }
      const auto result = oc::detectStepBlock(biased);
      ASSERT_TRUE(result.valid) << result.verdict;
      EXPECT_FALSE(result.zbase_coarse);
      EXPECT_LT((result.base_center - baseline.base_center).norm(), 0.001);
      EXPECT_LT(angleError(result.yaw_h, baseline.yaw_h), 0.3 * pi / 180);
    }
  }
  bool coarse = false;
  EXPECT_DOUBLE_EQ(oc::estimateStepBlockZbase({}, {}, -0.35, -0.39, 0.02,
    0.10, 0.08, nullptr, nullptr, &coarse), -0.35 + 0.01);
  EXPECT_TRUE(coarse);
}

TEST(StepBlockDetect, TapeTopReadHighDoesNotOverruleRingStep)
{
  // Rings (z, width) of a recorded scan at 0.7 m (case moving_small-shake, frame 4). The tape top read
  // -0.153 (short ranges lift it); the real base is about -0.195. The ring step must be kept, not
  // replaced by the tape fallback (which gave -0.149).
  const std::vector<std::array<double, 2>> rings = {{-0.156, 0.112}, {-0.147, 0.112}, {-0.138, 0.111},
    {-0.133, 0.121}, {-0.125, 0.100}, {-0.117, 0.067}, {-0.110, 0.057}, {-0.100, 0.063}, {-0.092, 0.061},
    {-0.083, 0.060}, {-0.075, 0.057}, {-0.066, 0.060}, {-0.057, 0.058}};
  std::vector<double> z, v;
  for (const auto & ring : rings) {
    for (double side : {-0.5, 0.0, 0.5}) {z.push_back(ring[0]); v.push_back(side * ring[1]);}
  }
  bool coarse = true;
  const double zbase = oc::estimateStepBlockZbase(z, v, -0.153, -0.251, 0.0087, 0.07, 0.07,
    nullptr, nullptr, &coarse);
  EXPECT_FALSE(coarse);
  EXPECT_NEAR(zbase, -0.1917, 0.001);
}

TEST(StepBlockDetect, RoiIndicesPreserveRawPixelsAndBandClouds)
{
  const auto cloud = sample({targetAt(1.8)});
  for (int mode : {0, 1, 2}) {
    oc::StepBlockParams params; params.edge_mode = mode;
    const auto result = oc::detectStepBlock(cloud, params);
    ASSERT_FALSE(result.roi_idx.empty());
    ASSERT_EQ(result.roi_idx.size(), result.roi_band.size());
    ASSERT_EQ(result.roi_idx.size(), result.roi_edge.size());
    EXPECT_EQ(result.roi_count, result.roi_idx.size());
    const auto edges = oc::stepBlockEdges(cloud, params.edge_tau);
    std::array<std::size_t, 5> counts{};
    for (std::size_t j = 0; j < result.roi_idx.size(); ++j) {
      const int i = result.roi_idx[j];
      ASSERT_GE(i, 0); ASSERT_LT(static_cast<std::size_t>(i), cloud.x.size());
      EXPECT_EQ(result.roi_edge[j], edges[i]);
      const auto code = result.roi_band[j];
      ASSERT_LE(code, 4);
      const oc::Cloud * band = code == 1 ? &result.lower : code == 2 ? &result.upper :
        code == 3 ? &result.tape : nullptr;
      if (band) {
        ASSERT_LT(counts[code], band->size());
        const auto & point = (*band)[counts[code]];
        const auto expected = oc::stepBlockPoint(cloud, i, edges, params);
        EXPECT_NEAR(point.x, code == 3 ? cloud.x[i] : expected.x, 1e-6);
        EXPECT_NEAR(point.y, code == 3 ? cloud.y[i] : expected.y, 1e-6);
        EXPECT_NEAR(point.z, code == 3 ? cloud.z[i] : expected.z, 1e-6);
      }
      ++counts[code];
      // The 5 m wall must never be snapped into the candidate ROI.
      EXPECT_LT(cloud.range[i], 2.1);
    }
    EXPECT_EQ(counts[1], result.lower_count);
    EXPECT_EQ(counts[2], result.upper_count);
    EXPECT_EQ(counts[3], result.tape_count);
  }
}

TEST(StepBlockDetect, TwoPointPinsRequireCleanConsistentInteriorReturns)
{
  oc::StepBlockFit fit; fit.x = {0, 0, 0.027, 0, 0};
  oc::Cloud above;
  for (float y : {-0.02f, 0.02f, 0.0f}) {
    pcl::PointXYZI q; q.x = -0.03f; q.y = y; q.z = 0.10f;
    above.push_back(q);
  }
  std::vector<double> z{0.10, 0.101}, v{-0.02, 0.02};
  std::vector<uint8_t> edges{0, 0};
  double base = 0;
  EXPECT_TRUE(oc::pinStepBlockZbase(above, z, v, 0.022, fit, {}, base, &edges));
  EXPECT_NEAR(base, 0.0005, 1e-6);
  edges[0] = 1; base = 0;
  EXPECT_FALSE(oc::pinStepBlockZbase(above, z, v, 0.022, fit, {}, base, &edges));
  edges[0] = 0; z[1] = 0.106; base = 0;
  EXPECT_FALSE(oc::pinStepBlockZbase(above, z, v, 0.022, fit, {}, base, &edges));
  z = {0.10, 0.101, 0.10}; v.push_back(0); edges = {1, 1, 1}; base = 0;
  EXPECT_TRUE(oc::pinStepBlockZbase(above, z, v, 0.022, fit, {}, base, &edges));
}

TEST(StepBlockDetect, MixedPixelIsSnappedWithItsOriginalIndex)
{
  auto cloud = sample({targetAt(1.8)});
  const auto baseline = oc::detectStepBlock(cloud);
  ASSERT_TRUE(baseline.valid);
  int mixed = -1;
  for (std::size_t j = 0; j < baseline.roi_idx.size(); ++j) {
    if (baseline.roi_band[j] == 1 && !baseline.roi_edge[j]) {mixed = baseline.roi_idx[j]; break;}
  }
  ASSERT_GE(mixed, 0);
  const double scale = (cloud.range[mixed] + 0.08) / cloud.range[mixed];
  cloud.x[mixed] *= scale; cloud.y[mixed] *= scale; cloud.z[mixed] *= scale;
  cloud.range[mixed] += 0.08;
  const auto result = oc::detectStepBlock(cloud);
  const auto found = std::find(result.roi_idx.begin(), result.roi_idx.end(), mixed);
  ASSERT_NE(found, result.roi_idx.end());
  const auto j = static_cast<std::size_t>(found - result.roi_idx.begin());
  EXPECT_EQ(result.roi_edge[j], 1);
  ASSERT_EQ(result.roi_band[j], 1);
  const auto offset = std::count(result.roi_band.begin(), result.roi_band.begin() + j, 1);
  const auto & snapped = result.lower[offset];
  EXPECT_LT(std::sqrt(snapped.x * snapped.x + snapped.y * snapped.y + snapped.z * snapped.z),
    cloud.range[mixed] - 0.05);
}

}  // namespace

TEST(StepBlockDetect, MissingHorizontalFacesUseLockedHeight)
{
  auto target = targetAt(2.7, pi / 2);
  target.bottom += 0.6 * 0.0122 * 2.7;
  auto cloud = sample({target});
  // Drop the horizontal faces, leaving the vertical-ring bracket nearly 8 mm low.
  for (std::size_t i = 0; i < cloud.valid.size(); ++i) {
    if (cloud.refl[i] < 150 && (std::abs(cloud.z[i] - target.bottom - 0.15) < 0.003 ||
      std::abs(cloud.z[i] - target.bottom - 0.23) < 0.003)) {cloud.valid[i] = 0;}
  }
  oc::StepBlockResult pinned;
  pinned.valid = true; pinned.zbase_pinned = true;
  pinned.cl = Eigen::Vector2d(target.x, target.y); pinned.zbase = target.bottom + 0.05;
  oc::StepBlockZbaseLock lock;
  lock.observe(pinned, {});
  const auto cold = oc::detectStepBlock(cloud);
  ASSERT_FALSE(cold.zbase_pinned);
  EXPECT_LT(cold.zbase - pinned.zbase, -0.007);
  const auto result = oc::detectStepBlock(cloud, {}, nullptr, &lock);
  ASSERT_TRUE(result.valid) << result.verdict;
  EXPECT_TRUE(result.zbase_from_lock);
  EXPECT_TRUE(result.zbase_coarse);
  EXPECT_LT(result.width_ratio, 0.75);
  EXPECT_DOUBLE_EQ(result.zbase, pinned.zbase);
  EXPECT_NEAR(result.base_center.z(), target.bottom, 1e-12);
  EXPECT_GT(std::abs(result.zbase - cold.zbase), 0.007);
}

TEST(StepBlockDetect, ZbaseLockMedianGateExpiryAndPinnedOnlyUpdates)
{
  oc::StepBlockParams p;
  oc::StepBlockZbaseLock lock;
  oc::StepBlockResult r;
  r.valid = true; r.zbase_pinned = true; r.cl = Eigen::Vector2d(1.8, 0);
  for (int i = 0; i < 12; ++i) {r.zbase = -0.35 + i * 0.001; lock.observe(r, p);}
  double z = 0;
  ASSERT_EQ(lock.samples.size(), 10u);
  ASSERT_TRUE(lock.value(r.cl, p, z));
  EXPECT_NEAR(z, -0.3435, 1e-12);
  EXPECT_FALSE(lock.value(Eigen::Vector2d(2.7, 0), p, z));
  r.zbase_pinned = false; r.zbase = 0.5; lock.observe(r, p);
  ASSERT_TRUE(lock.value(r.cl, p, z)); EXPECT_NEAR(z, -0.3435, 1e-12);
  for (int i = 0; i < 30; ++i) {lock.advance(p);}
  EXPECT_TRUE(lock.value(r.cl, p, z));
  lock.advance(p); EXPECT_FALSE(lock.value(r.cl, p, z));
  r.zbase_pinned = true; r.zbase = -0.36; lock.observe(r, p);
  EXPECT_TRUE(lock.value(r.cl, p, z)); EXPECT_DOUBLE_EQ(z, -0.36);
  r.valid = false; r.zbase = 0.5; lock.observe(r, p);
  EXPECT_TRUE(lock.value(r.cl, p, z)); EXPECT_DOUBLE_EQ(z, -0.36);
}

TEST(StepBlockDetect, BaseReturnsCannotPinTheLowerBlockTop)
{
  oc::Cloud above;
  std::vector<double> z, v;
  // Real-bag failure: base-height interior points were interpreted as the
  // lower top and averaged with the true top, moving zbase down by 50 mm.
  for (double height : {-0.35, -0.25}) {
    for (double y : {-0.02, 0.0, 0.02}) {
      pcl::PointXYZI q; q.x = 1.77f; q.y = y; q.z = height;
      above.push_back(q); z.push_back(height); v.push_back(y);
    }
  }
  oc::StepBlockFit fit; fit.x = {1.8, 0.0, 1.827, 0.0, 0.0};
  double base = -0.35;
  ASSERT_TRUE(oc::pinStepBlockZbase(above, z, v, 0.022, fit, {}, base));
  EXPECT_NEAR(base, -0.35, 1e-12);
}

TEST(StepBlockDetect, MissingAdjacentFaceRingDoesNotRaiseBaseBracket)
{
  oc::Cloud above;
  std::vector<double> z, v;
  for (const auto & face : {std::array<double, 2>{1.7425, -0.263},
    {1.797, -0.199}, {1.797, -0.168}}) {
    for (double y : {-0.02, 0.0, 0.02}) {
      pcl::PointXYZI q; q.x = face[0]; q.y = y; q.z = face[1];
      above.push_back(q); z.push_back(face[1]); v.push_back(y);
    }
  }
  oc::StepBlockFit fit; fit.x = {1.8, 0.0, 1.827, 0.0, 0.0};
  double base = -0.339;
  // The upper ring at -0.231 has no usable fitted-face witnesses. Taking the
  // next ring at -0.199 used to lift the structural midpoint by 7.5 mm.
  EXPECT_FALSE(oc::pinStepBlockZbase(above, z, v, 0.033, fit, {}, base));
  EXPECT_DOUBLE_EQ(base, -0.339);
}

TEST(StepBlockDetect, WallBehindAtUpperBoxHeightIsNotTheUpperBox)
{
  // 2026-12-15, floating: a wall 0.18 m behind the block, seen only from the upper box's height up,
  // read as a 0.29 m wide upper box (width ratio 3, 0 of 97 scans detected).
  const auto target = targetAt(0.94);
  auto cloud = sample({target});
  const double bearing = std::atan2(target.y, target.x);
  for (int row = 0; row < cloud.height; ++row) {
    const double altitude = -pi / 4 + row * (pi / 2) / 127;
    for (int col = 0; col < cloud.width; ++col) {
      const std::size_t i = row * cloud.width + col;
      const double azimuth = col * 2 * pi / cloud.width;
      const Eigen::Vector3d ray(std::cos(altitude) * std::cos(azimuth),
        std::cos(altitude) * std::sin(azimuth), std::sin(altitude));
      // near face 0.10 m behind the block's centre, from the top of the lower box up
      double hit = boxHit(ray, 1.34 * std::cos(bearing), 1.34 * std::sin(bearing), bearing, 0.6,
        target.bottom + 0.15, 0.3);
      if (!std::isfinite(hit) || (cloud.valid[i] && hit >= cloud.range[i])) {continue;}
      hit += (static_cast<int>((i * 7) % 5) - 2) * 0.001;
      cloud.x[i] = static_cast<float>(hit * ray.x());
      cloud.y[i] = static_cast<float>(hit * ray.y());
      cloud.z[i] = static_cast<float>(hit * ray.z());
      cloud.range[i] = static_cast<float>(hit);
      cloud.refl[i] = 60; cloud.valid[i] = 1;
    }
  }
  oc::StepBlockParams p;
  p.roi_half_near = 0.20; p.roi_range_depth = 0.45;   // the launch's region, as recorded
  const auto off = oc::detectStepBlock(cloud, p);
  EXPECT_FALSE(off.valid);
  EXPECT_FALSE(off.step_found);   // the wall fills every ring over the lower box
  p.upper_outline_tol = 0.015;
  const auto result = oc::detectStepBlock(cloud, p);
  ASSERT_TRUE(result.valid) << result.verdict;
  EXPECT_TRUE(result.step_found);   // found on the second look, inside the outline
  EXPECT_LT((result.cl - Eigen::Vector2d(target.x, target.y)).norm(), 0.006);
}

TEST(StepBlockDetect, TellsTheAgentsApartByTheStripsOnTheBand)
{
  // 2026-12-21: dark strips every 20 deg on the reflective band of agent 1, every 45 deg on that of agent 2.
  oc::StepBlockParams p;
  p.tape_pitch_split = 0.045;
  auto fine = targetAt(1.0), coarse = targetAt(1.0);
  fine.strip_deg = 20; fine.strip_dark_deg = 10;
  coarse.strip_deg = 45; coarse.strip_dark_deg = 20;
  for (double range : {0.5, 1.0}) {
    SCOPED_TRACE(range);
    for (auto * t : {&fine, &coarse}) {t->x = targetAt(range).x; t->y = targetAt(range).y;}
    const auto a = oc::detectStepBlock(sample({fine}), p);
    const auto b = oc::detectStepBlock(sample({coarse}), p);
    const auto plain = oc::detectStepBlock(sample({targetAt(range)}), p);
    ASSERT_TRUE(a.valid) << a.verdict;
    ASSERT_TRUE(b.valid) << b.verdict;
    ASSERT_TRUE(plain.valid) << plain.verdict;
    EXPECT_EQ(a.agent_id, 1) << a.tape_blocks << " stretches, " << a.tape_pitch;
    EXPECT_EQ(b.agent_id, 2) << b.tape_blocks << " stretches, " << b.tape_pitch;
    EXPECT_EQ(plain.agent_id, 1) << plain.tape_blocks << " stretches, " << plain.tape_pitch;   // unbroken: agent 1 looks so from afar
  }
  EXPECT_EQ(oc::detectStepBlock(sample({fine})).agent_id, 0);   // off unless asked for
  p.tape_pitch_max_range = 0.8;
  EXPECT_EQ(oc::detectStepBlock(sample({fine}), p).agent_id, 0);   // too far to read the strips
}
