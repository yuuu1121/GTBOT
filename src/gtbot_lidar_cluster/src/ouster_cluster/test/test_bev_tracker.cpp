#include <gtest/gtest.h>
#include <cmath>

#include "ouster_cluster/bev_tracker.hpp"

using ouster_cluster::BevMeasurement;
using ouster_cluster::BevTrack;
using ouster_cluster::BevTracker;
using ouster_cluster::BevTrackerParams;

namespace
{
BevMeasurement measAt(double x, double y, double yaw = 0.0)
{
  BevMeasurement m;
  m.center = Eigen::Vector2d(x, y);
  m.half = Eigen::Vector2d(0.1, 0.05);
  m.yaw = yaw;
  m.z_min = 0.0;
  m.z_max = 0.3;
  return m;
}
}  // namespace

// Confirmation gate.
TEST(BevTracker, ConfirmationGate)
{
  BevTrackerParams p; p.confirm_frames = 2;
  BevTracker tr(p);
  EXPECT_TRUE(tr.update({measAt(1, 0)}, 0.1).empty());
  EXPECT_EQ(tr.update({measAt(1, 0)}, 0.1).size(), 1u);
}

// z gate: a measurement 0.11 m beside AND 0.11 m below a confirmed track is
// within match_distance in xy but must not capture the track when the z gate
// is on; with the gate off it does (legacy behaviour).
TEST(BevTracker, ZGateRejectsLowerNeighbour)
{
  auto plate = measAt(1.0, 0.0);  plate.z_min = -0.38; plate.z_max = -0.28;
  auto stand = measAt(1.0, 0.11); stand.z_min = -0.49; stand.z_max = -0.39;
  for (double zg : {0.05, 0.0}) {
    BevTrackerParams p; p.confirm_frames = 2; p.match_distance = 0.12; p.match_z_distance = zg;
    BevTracker tr(p);
    tr.update({plate}, 0.1);
    tr.update({plate}, 0.1);  // plate track confirmed
    const auto out = tr.update({stand}, 0.1);
    // gate on: the stand is rejected and opens a new (still unconfirmed) track,
    // so only the coasting plate track is published; gate off: it is captured.
    ASSERT_EQ(out.size(), 1u);
    if (zg > 0.0) {
      EXPECT_NEAR(out[0].center.y(), 0.0, 1e-9) << "track must coast, not jump to the stand";
      EXPECT_EQ(out[0].misses, 1);
      EXPECT_EQ(tr.tracks().size(), 2u);
    } else {
      EXPECT_GT(out[0].center.y(), 0.04) << "gate off: xy match captures the track";
    }
  }
}

// Stationary object: center converges, velocity stays ~0.
TEST(BevTracker, StationaryConverges)
{
  BevTrackerParams p; p.pos_alpha = 0.5; p.vel_alpha = 0.3; p.confirm_frames = 1;
  BevTracker tr(p);
  const double nz[6] = {0.02, -0.02, 0.01, -0.015, 0.012, -0.008};
  BevTrack last;
  for (double n : nz) {
    auto out = tr.update({measAt(2.0 + n, 3.0)}, 0.1);
    ASSERT_EQ(out.size(), 1u);
    last = out[0];
  }
  EXPECT_NEAR(last.center.x(), 2.0, 0.03);
  EXPECT_NEAR(last.center.y(), 3.0, 0.03);
  EXPECT_LT(last.vel.norm(), 0.15);  // essentially still
}

// KEY TEST: constant-velocity motion has no lag once velocity converges.
// Object moves +1 m/s in x (0.1 m per 0.1 s frame). After several frames the
// tracked center should sit essentially ON the latest measurement, not behind.
TEST(BevTracker, ConstantVelocityNoLag)
{
  BevTrackerParams p; p.pos_alpha = 0.5; p.vel_alpha = 0.5; p.confirm_frames = 1;
  BevTracker tr(p);
  const double dt = 0.1, speed = 1.0, step = speed * dt;  // 0.1 m/frame
  double x = 0.0;
  BevTrack last;
  for (int i = 0; i < 20; ++i) {
    x += step;
    auto out = tr.update({measAt(x, 0.0)}, dt);
    ASSERT_EQ(out.size(), 1u);
    last = out[0];
  }
  // velocity converged near true speed
  EXPECT_NEAR(last.vel.x(), speed, 0.15);
  // tracked center is at (not behind) the latest observation — lag < 3 cm
  EXPECT_NEAR(last.center.x(), x, 0.03);
}

// A plain-EMA (no prediction) would lag here; confirm our predictor beats that.
// Sanity: with prediction the residual is far smaller than one step.
TEST(BevTracker, PredictionBeatsPlainLag)
{
  BevTrackerParams p; p.pos_alpha = 0.3; p.vel_alpha = 0.5; p.confirm_frames = 1;
  BevTracker tr(p);
  const double dt = 0.1, step = 0.1;
  double x = 0.0;
  BevTrack last;
  for (int i = 0; i < 25; ++i) {
    x += step;
    last = tr.update({measAt(x, 0.0)}, dt).at(0);
  }
  const double lag = std::abs(x - last.center.x());
  EXPECT_LT(lag, step);  // less than one full step of lag
}

// Track dies after max_missed consecutive misses.
TEST(BevTracker, TrackDies)
{
  BevTrackerParams p; p.confirm_frames = 1; p.max_missed = 3;
  BevTracker tr(p);
  tr.update({measAt(1, 0)}, 0.1);
  ASSERT_EQ(tr.tracks().size(), 1u);
  for (int i = 0; i < 3; ++i) {tr.update({}, 0.1);}
  EXPECT_EQ(tr.tracks().size(), 1u);
  tr.update({}, 0.1);
  EXPECT_TRUE(tr.tracks().empty());
}

// dt is clamped so a huge gap does not fling the prediction across the map.
TEST(BevTracker, DtClamped)
{
  BevTrackerParams p; p.confirm_frames = 1; p.pos_alpha = 0.5; p.vel_alpha = 0.5;
  p.max_dt = 0.3;
  BevTracker tr(p);
  // build up a velocity of ~1 m/s
  double x = 0.0;
  for (int i = 0; i < 10; ++i) {x += 0.1; tr.update({measAt(x, 0)}, 0.1);}
  // now a miss with a huge dt: prediction advances by vel*clamped_dt, not vel*100
  const double before = tr.tracks().at(0).center.x();
  tr.update({}, 100.0);   // would be +100 m if unclamped
  const double after = tr.tracks().at(0).center.x();
  EXPECT_LT(after - before, 1.0);  // clamped to <= ~vel*0.3
}

// Two tracks, two measurements, no crossover.
TEST(BevTracker, MatchingNoCrossover)
{
  BevTrackerParams p; p.confirm_frames = 1; p.match_distance = 0.5;
  BevTracker tr(p);
  tr.update({measAt(0, 0), measAt(3, 0)}, 0.1);
  ASSERT_EQ(tr.tracks().size(), 2u);
  tr.update({measAt(0.05, 0), measAt(3.05, 0)}, 0.1);
  EXPECT_EQ(tr.tracks().size(), 2u);
}

// Yaw with noise converges smoothly and stays near the true heading.
TEST(BevTracker, YawConverges)
{
  BevTrackerParams p; p.confirm_frames = 1; p.yaw_alpha = 0.3;
  BevTracker tr(p);
  const double truth = 30.0 * M_PI / 180.0;
  const double nz[6] = {0.05, -0.05, 0.03, -0.04, 0.02, -0.03};
  BevTrack last;
  for (double n : nz) {
    last = tr.update({measAt(0, 0, truth + n)}, 0.1).at(0);
  }
  EXPECT_NEAR(ouster_cluster::bevWrapAngle(last.yaw - truth), 0.0, 0.05);
}

// PCA sign flip: yaw alternating theta and theta+pi is the SAME box; folding
// must keep the tracked yaw steady, not oscillate.
TEST(BevTracker, YawPiFlipStable)
{
  BevTrackerParams p; p.confirm_frames = 1; p.yaw_alpha = 0.3;
  BevTracker tr(p);
  const double theta = 20.0 * M_PI / 180.0;
  BevTrack last;
  for (int i = 0; i < 8; ++i) {
    double meas = (i % 2 == 0) ? theta : theta + M_PI;  // identical footprint
    last = tr.update({measAt(0, 0, meas)}, 0.1).at(0);
  }
  const double diff = std::abs(ouster_cluster::bevWrapAngle(last.yaw - theta));
  EXPECT_LT(diff, 10.0 * M_PI / 180.0);  // stayed near theta, no 180 jump
}


// The default must retain position-alpha XY size and unfiltered z bounds.
TEST(BevTracker, DefaultRetainsLegacySizeAndHeight)
{
  BevTrackerParams p; p.confirm_frames = 1; p.pos_alpha = 0.25;
  BevTracker tr(p);
  tr.update({measAt(1, 0)}, 0.1);
  auto m = measAt(1.08, 0); m.half = Eigen::Vector2d(0.14, 0.09);
  m.z_min = 0.1; m.z_max = 0.5;
  const auto out = tr.update({m}, 0.1);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_NEAR(out[0].center.x(), 1.02, 1e-12);
  EXPECT_NEAR(out[0].half.x(), 0.11, 1e-12);
  EXPECT_NEAR(out[0].half.y(), 0.06, 1e-12);
  EXPECT_DOUBLE_EQ(out[0].z_min, m.z_min);
  EXPECT_DOUBLE_EQ(out[0].z_max, m.z_max);
}

// Size smoothing must not slow the existing XY position/velocity tracker.
TEST(BevTracker, SizeAlphaIndependentOfPosition)
{
  BevTrackerParams p; p.confirm_frames = 1; p.pos_alpha = 0.5; p.size_alpha = 0.2;
  BevTracker tr(p);
  p.size_alpha = -1.0;
  BevTracker legacy(p);
  const auto first = measAt(1, 0);
  tr.update({first}, 0.1); legacy.update({first}, 0.1);
  auto m = measAt(1.08, 0.02); m.half = Eigen::Vector2d(0.14, 0.09);
  const auto out = tr.update({m}, 0.1);
  const auto ref = legacy.update({m}, 0.1);
  ASSERT_EQ(out.size(), 1u);
  ASSERT_EQ(ref.size(), 1u);
  EXPECT_NEAR(out[0].half.x(), 0.108, 1e-12);
  EXPECT_NEAR(out[0].half.y(), 0.058, 1e-12);
  EXPECT_EQ(out[0].center, ref[0].center);
  EXPECT_EQ(out[0].vel, ref[0].vel);
}

// Center motion and height changes need different gains, not bound-wise EMA.
TEST(BevTracker, HeightUsesSizeAlphaAndZCenterUsesPositionAlpha)
{
  BevTrackerParams p; p.confirm_frames = 1; p.pos_alpha = 0.5; p.size_alpha = 0.2;
  BevTracker tr(p);
  auto m = measAt(1, 0); m.z_min = -0.4; m.z_max = -0.3;
  const auto first = tr.update({m}, 0.1);
  ASSERT_EQ(first.size(), 1u);
  EXPECT_DOUBLE_EQ(first[0].z_min, m.z_min);
  EXPECT_DOUBLE_EQ(first[0].z_max, m.z_max);
  EXPECT_EQ(first[0].half, m.half);
  m.z_min = -0.38; m.z_max = -0.24;  // midpoint -0.31, height 0.14
  const auto out = tr.update({m}, 0.1);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_NEAR(out[0].z_min, -0.384, 1e-12);  // midpoint -0.33, height 0.108
  EXPECT_NEAR(out[0].z_max, -0.276, 1e-12);
  const auto coast = tr.update({}, 0.1);
  ASSERT_EQ(coast.size(), 1u);
  EXPECT_DOUBLE_EQ(coast[0].z_min, out[0].z_min);
  EXPECT_DOUBLE_EQ(coast[0].z_max, out[0].z_max);
  EXPECT_EQ(coast[0].half, out[0].half);
}

// A lagging display must not fragment a track moving 4 cm/frame through a 5 cm gate.
TEST(BevTracker, ZAssociationUsesLastObservationDespiteDisplayLag)
{
  BevTrackerParams p; p.confirm_frames = 1; p.pos_alpha = 0.2; p.size_alpha = 0.2;
  p.match_z_distance = 0.05;
  BevTracker tr(p);
  for (int i = 0; i < 6; ++i) {
    auto m = measAt(1, 0); m.z_min = 0.04 * i; m.z_max = m.z_min + 0.1;
    const auto out = tr.update({m}, 0.1);
    ASSERT_EQ(out.size(), 1u);
    EXPECT_EQ(out[0].id, 0);
    EXPECT_EQ(out[0].misses, 0);
    if (i == 5) {EXPECT_LT(out[0].z_min, 0.15);}
  }
  EXPECT_EQ(tr.tracks().size(), 1u);
  auto jump = measAt(1, 0); jump.z_min = 0.30; jump.z_max = 0.40;
  tr.update({jump}, 0.1);
  EXPECT_EQ(tr.tracks().size(), 2u);  // the raw z gate still rejects a true jump
}

// Both explicit gain endpoints are useful: freeze size or follow size immediately.
TEST(BevTracker, SizeAlphaEndpoints)
{
  for (double alpha : {0.0, 1.0}) {
    BevTrackerParams p; p.confirm_frames = 1; p.pos_alpha = 0.5; p.size_alpha = alpha;
    BevTracker tr(p);
    auto m = measAt(1, 0); m.z_min = -0.4; m.z_max = -0.3;
    tr.update({m}, 0.1);
    m.half.x() = 0.2; m.z_min = -0.45; m.z_max = -0.25;
    const auto out = tr.update({m}, 0.1);
    ASSERT_EQ(out.size(), 1u);
    EXPECT_NEAR(out[0].half.x(), alpha == 0.0 ? 0.1 : 0.2, 1e-12);
    EXPECT_NEAR(out[0].z_max - out[0].z_min, alpha == 0.0 ? 0.1 : 0.2, 1e-12);
  }
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
