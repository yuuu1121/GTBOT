#include <gtest/gtest.h>
#include <random>
#include <numeric>
#include "ouster_cluster/step_block_kf.hpp"

namespace oc = ouster_cluster;
namespace
{
constexpr double rad = M_PI / 180.0;
struct Samples
{
  std::mt19937 rng{417};
  std::normal_distribution<double> normal{0, 1};
  oc::StepBlockIcpResult measurement(double x = 2, double y = 0, double yaw = 0,
    bool noisy = true)
  {
    oc::StepBlockIcpResult r;
    r.valid = true; r.t << x, y, -0.3; r.yaw = yaw;
    r.cov.setZero();
    r.cov.diagonal() << 1e-6, 1e-6, rad * rad, rad * rad, std::pow(1.3 * rad, 2);
    if (noisy) {r.t.x() += .001 * normal(rng); r.t.y() += .001 * normal(rng);
      r.yaw = oc::stepKfWrap(r.yaw + 1.3 * rad * normal(rng));}
    return r;
  }
};
double mean(const std::vector<double> & v)
{return std::accumulate(v.begin(), v.end(), 0.0) / v.size();}
double stddev(const std::vector<double> & v)
{double s = 0, m = mean(v); for (double x : v) {s += (x - m) * (x - m);} return std::sqrt(s / v.size());}
}

TEST(StepBlockKf, StaticConvergence)
{
  Samples samples; oc::StepBlockKf filter; std::vector<double> x, y, yaw;
  oc::StepBlockKfResult out;
  for (int i = 0; i < 300; ++i) {
    out = filter.step(samples.measurement(), .1, 1e-6);
    ASSERT_TRUE(out.valid);
    if (i >= 30) {x.push_back(out.t.x()); y.push_back(out.t.y()); yaw.push_back(out.yaw);}
  }
  std::cout << "static std mm/deg=" << stddev(x) * 1000 << ',' << stddev(y) * 1000
            << ',' << stddev(yaw) / rad << '\n';
  EXPECT_LE(stddev(x), .0005); EXPECT_LE(stddev(y), .0005); EXPECT_LE(stddev(yaw), .5 * rad);
  EXPECT_NEAR(mean(x), 2, .0003); EXPECT_NEAR(mean(y), 0, .0003); EXPECT_NEAR(mean(yaw), 0, .3 * rad);
  EXPECT_TRUE(out.stationary);
}

TEST(StepBlockKf, ConstantVelocityNoLag)
{
  Samples samples; oc::StepBlockKf filter;
  for (int i = 0; i < 30; ++i) {filter.step(samples.measurement(2, 0, 0, false), .1, 1e-6);}
  double onset_motion = 0, max_position = 0, max_yaw = 0;
  for (int i = 1; i <= 200; ++i) {
    const double x = 2 + .05 * i, yaw = oc::stepKfWrap(3 * rad * i);
    const auto out = filter.step(samples.measurement(x, 0, yaw, false), .1, 1e-6);
    if (i <= 3) {onset_motion = std::max(onset_motion, out.motion_factor);}
    if (i >= 30) {ASSERT_TRUE(out.valid); max_position = std::max(max_position, std::abs(out.t.x() - x));
      max_yaw = std::max(max_yaw, std::abs(oc::stepKfWrap(out.yaw - yaw)));}
  }
  EXPECT_GT(onset_motion, .5); EXPECT_LE(max_position, .01); EXPECT_LE(max_yaw, rad);
  EXPECT_LE(max_position / .05, .2);
}

TEST(StepBlockKf, TurnOnsetTransient)
{
  Samples samples; oc::StepBlockKf filter;
  for (int i = 0; i < 50; ++i) {filter.step(samples.measurement(2, 0, 0, false), .1, 1e-6);}
  double yaw = 0, peak = 0, onset_motion = 0; int settling = -1;
  for (int i = 1; i <= 30; ++i) {
    yaw += std::min(30.0, i * 10.0) * rad * .1;
    const auto out = filter.step(samples.measurement(2, 0, yaw, false), .1, 1e-6);
    ASSERT_TRUE(out.valid);
    const double error = std::abs(oc::stepKfWrap(out.yaw - yaw)); peak = std::max(peak, error);
    if (i <= 6) {onset_motion = std::max(onset_motion, out.motion_factor);}
    if (i >= 3 && error <= 3 * rad && settling < 0) {settling = i - 3;}
  }
  std::cout << "turn peak yaw deg=" << peak / rad << " settling frames=" << settling << '\n';
  EXPECT_GT(onset_motion, 0); EXPECT_LT(peak, 6 * rad); EXPECT_GE(settling, 0); EXPECT_LE(settling, 3);
  // Sustained 270 deg/s onset must pass the separate admission covariance
  // within two frames, while IndependentOutliers retains the 40 degree gate.
  filter.reset();
  for (int i = 0; i < 100; ++i) {filter.step(samples.measurement(2, 0, 0, false), .1, 1e-6);}
  int admitted = 0;
  for (int i = 1; i <= 2; ++i) {
    const auto out = filter.step(samples.measurement(2, 0, 27 * i * rad, false), .1, 1e-6);
    std::cout << "27deg onset frame=" << i << " gate_chi2=" << out.innovation_chi2
              << " motion=" << out.motion_factor << " rejected=" << out.rejected << '\n';
    if (!out.rejected && !admitted) {admitted = i;}
  }
  EXPECT_GE(admitted, 1); EXPECT_LE(admitted, 2);
}

TEST(StepBlockKf, WrapAround)
{
  Samples samples; oc::StepBlockKf filter; double previous = 170 * rad;
  for (int i = 0; i < 100; ++i) {
    const auto out = filter.step(samples.measurement(2, 0, oc::stepKfWrap((170 + i) * rad), false), .1, 1e-6);
    ASSERT_TRUE(out.valid); EXPECT_LE(out.yaw, M_PI); EXPECT_GT(out.yaw, -M_PI);
    EXPECT_LT(std::abs(oc::stepKfWrap(out.yaw - previous)), 2 * rad); previous = out.yaw;
    EXPECT_FALSE(out.rejected);
  }
}

TEST(StepBlockKf, AmbiguousAndGaps)
{
  Samples samples; oc::StepBlockKf filter; oc::StepBlockKfResult out;
  for (int i = 0; i < 40; ++i) {auto m = samples.measurement(); m.ambiguous = i > 20; out = filter.step(m, .1, 1e-6);}
  double variance = out.pose_cov(0, 0);
  for (int i = 1; i <= 5; ++i) {
    out = filter.step({}, .1, 1e-6); EXPECT_TRUE(out.valid); EXPECT_EQ(out.frames_since_update, i);
    EXPECT_GT(out.pose_cov(0, 0), variance); variance = out.pose_cov(0, 0);
  }
  out = filter.step(samples.measurement(), .1, 1e-6); EXPECT_TRUE(out.valid); EXPECT_EQ(out.frames_since_update, 0);
  for (int i = 0; i < 10; ++i) {out = filter.step({}, .1, 1e-6);}
  EXPECT_FALSE(out.valid);
  out = filter.step(samples.measurement(3, 1, .2, false), .1, 1e-6);
  ASSERT_TRUE(out.valid); EXPECT_DOUBLE_EQ(out.t.x(), 3); EXPECT_DOUBLE_EQ(out.vx, 0);
}

TEST(StepBlockKf, OutlierGate)
{
  Samples samples; oc::StepBlockKf filter; oc::StepBlockKfResult out;
  for (int i = 0; i < 60; ++i) {out = filter.step(samples.measurement(2, 0, 0, false), .1, 1e-6);}
  const auto before = out;
  out = filter.step(samples.measurement(2.05, 0, 40 * rad, false), .1, 1e-6);
  EXPECT_TRUE(out.rejected); EXPECT_EQ(out.rejects, before.rejects + 1);
  EXPECT_NEAR(out.t.x(), before.t.x(), .001); EXPECT_NEAR(out.yaw, before.yaw, .5 * rad);
}

TEST(StepBlockKf, CovarianceConsistency)
{
  // Known white-acceleration truth with fixed process noise isolates covariance
  // propagation from adaptive model selection, which is tested above.
  Samples samples; oc::StepBlockKfParams p;
  p.accel_std = p.accel_std_min = .05; p.alpha_std = p.alpha_std_min = 3;
  p.gate_chi2 = 1e6;
  oc::StepBlockKf filter; Eigen::Vector3d position(2, 0, 0), velocity = Eigen::Vector3d::Zero();
  std::vector<double> nees;
  for (int i = 0; i < 500; ++i) {
    Eigen::Vector3d acceleration(.05 * samples.normal(samples.rng), .05 * samples.normal(samples.rng),
      3 * rad * samples.normal(samples.rng));
    position += .1 * velocity + .005 * acceleration; velocity += .1 * acceleration;
    const auto out = filter.step(samples.measurement(position.x(), position.y(), position.z()), .1, 1e-6, p);
    if (i >= 30) {
      Eigen::Vector3d e(out.t.x() - position.x(), out.t.y() - position.y(), oc::stepKfWrap(out.yaw - position.z()));
      Eigen::Matrix3d cov; const int axes[]{0, 1, 5};
      for (int a = 0; a < 3; ++a) {for (int b = 0; b < 3; ++b) {cov(a, b) = out.pose_cov(axes[a], axes[b]);}}
      nees.push_back(e.dot(cov.ldlt().solve(e)));
    }
  }
  std::cout << "pose NEES=" << mean(nees) << '\n'; EXPECT_GE(mean(nees), 2.4); EXPECT_LE(mean(nees), 3.6);
}

TEST(StepBlockKf, DtFallbackAndCovarianceMapping)
{
  Samples samples; oc::StepBlockKf a, b;
  const auto m = samples.measurement(2, 0, 0, false);
  a.step(m, .1, 4e-6); b.step(m, .1, 4e-6);
  const auto x = a.step({}, -1, 4e-6), y = b.step({}, .1, 4e-6);
  EXPECT_TRUE(x.pose_cov.isApprox(y.pose_cov)); EXPECT_DOUBLE_EQ(x.pose_cov(2, 2), 4e-6);
  EXPECT_DOUBLE_EQ(x.pose_cov(3, 3), m.cov(2, 2)); EXPECT_DOUBLE_EQ(x.pose_cov(4, 4), m.cov(3, 3));
  EXPECT_GT(x.twist_cov(2, 2), 1e5); // unestimated axes must not claim certainty
}

TEST(StepBlockKf, IndependentOutliers)
{
  for (bool angular : {false, true}) {
    Samples samples; oc::StepBlockKf filter; oc::StepBlockKfResult out;
    for (int i = 0; i < 60; ++i) {out = filter.step(samples.measurement(2, 0, 0, false), .1, 1e-6);}
    out = filter.step(samples.measurement(angular ? 2 : 2.05, 0, angular ? 40 * rad : 0, false), .1, 1e-6);
    EXPECT_TRUE(out.rejected); EXPECT_EQ(out.rejects, 1u);
    EXPECT_NEAR(out.t.x(), 2, .001); EXPECT_NEAR(out.yaw, 0, .5 * rad);
    for (int i = 0; i < 10; ++i) {out = filter.step({}, .1, 1e-6);}
    EXPECT_FALSE(out.valid); EXPECT_EQ(out.rejects, 1u);
    out = filter.step(samples.measurement(2, 0, 0, false), .1, 1e-6);
    EXPECT_TRUE(out.valid); EXPECT_EQ(out.rejects, 1u);
  }
}

TEST(StepBlockKf, MeasurementCovarianceAndInvalidInput)
{
  Samples samples; oc::StepBlockKf filter;
  auto m = samples.measurement(2, 0, 0, false);
  m.cov(0, 1) = m.cov(1, 0) = 2e-7;
  m.cov(0, 4) = m.cov(4, 0) = 1e-6;
  const auto first = filter.step(m, .1, 2e-8);
  EXPECT_DOUBLE_EQ(first.pose_cov(2, 2), 2e-8);
  EXPECT_DOUBLE_EQ(first.pose_cov(0, 1), 2e-7);
  EXPECT_DOUBLE_EQ(first.pose_cov(0, 5), 1e-6);
  m.t.x() = std::numeric_limits<double>::quiet_NaN();
  const auto gap = filter.step(m, .1, 2e-8);
  EXPECT_TRUE(gap.valid); EXPECT_EQ(gap.frames_since_update, 1);
  EXPECT_TRUE(gap.pose_cov.allFinite()); EXPECT_GT(gap.pose_cov(0, 0), first.pose_cov(0, 0));
}

TEST(StepBlockKf, RuntimeBudget)
{
  Samples samples; oc::StepBlockKf filter;
  const auto m = samples.measurement(2, 0, 0, false);
  constexpr int frames = 10000;
  const auto start = std::chrono::steady_clock::now();
  double checksum = 0;
  for (int i = 0; i < frames; ++i) {checksum += filter.step(m, .1, 1e-6).t.x();}
  const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - start).count() / frames;
  std::cout << "KF mean runtime us=" << us << '\n';
  EXPECT_NEAR(checksum, frames * 2., 1e-6); EXPECT_LT(us, 50);
}


TEST(StepBlockKf, StaticHeavyTail)
{
  Samples samples; oc::StepBlockKf filter;
  std::uniform_real_distribution<double> uniform(0, 1);
  std::vector<double> x, y, yaw;
  for (int i = 0; i < 300; ++i) {
    auto m = samples.measurement(2, 0, 0, false);
    m.t.x() += .0009 * samples.normal(samples.rng);
    m.t.y() += .0009 * samples.normal(samples.rng);
    m.yaw += .7 * rad * samples.normal(samples.rng);
    if (uniform(samples.rng) < .08) {
      m.yaw += (uniform(samples.rng) < .5 ? -1 : 1) * (3 + 7 * uniform(samples.rng)) * rad;
    }
    if (uniform(samples.rng) < .02) {
      m.t.x() += (uniform(samples.rng) < .5 ? -1 : 1) * .005;
      m.t.y() += (uniform(samples.rng) < .5 ? -1 : 1) * .005;
    }
    const auto out = filter.step(m, .1, 1e-6);
    ASSERT_TRUE(out.valid);
    if (i >= 30) {x.push_back(out.t.x()); y.push_back(out.t.y()); yaw.push_back(out.yaw);}
  }
  std::cout << "heavy-tail std mm/deg=" << stddev(x) * 1000 << ',' << stddev(y) * 1000
            << ',' << stddev(yaw) / rad << '\n';
  EXPECT_LE(stddev(x), .0005); EXPECT_LE(stddev(y), .0005); EXPECT_LE(stddev(yaw), .5 * rad);
  EXPECT_NEAR(mean(x), 2, .0003); EXPECT_NEAR(mean(y), 0, .0003); EXPECT_NEAR(mean(yaw), 0, .3 * rad);
}

TEST(StepBlockKf, ImuYawPredictionLeavesCovarianceAndFallbackUnchanged)
{
  Samples samples;
  oc::StepBlockKf baseline, gyro;
  const auto initial = samples.measurement(2, 0, 0, false);
  baseline.step(initial, .1, 1e-6);
  gyro.step(initial, .1, 1e-6, {}, -.4);
  oc::StepBlockIcpResult missing;
  for (int i = 1; i <= 5; ++i) {
    const auto a = baseline.step(missing, .1, 1e-6);
    const auto b = gyro.step(missing, .1, 1e-6, {}, -.4);
    EXPECT_NEAR(b.yaw, -.04 * i, 1e-12);
    EXPECT_DOUBLE_EQ(a.yaw, 0);
    EXPECT_EQ(a.rejected, b.rejected);
    EXPECT_EQ(a.frames_since_update, b.frames_since_update);
    EXPECT_TRUE(a.pose_cov.isApprox(b.pose_cov, 1e-12));
    EXPECT_TRUE(a.twist_cov.isApprox(b.twist_cov, 1e-12));
  }
  const auto a = gyro.step(missing, .1, 1e-6);
  EXPECT_NEAR(a.yaw, -.24, 1e-12);  // preserve physical rate when IMU disappears
}

TEST(StepBlockKf, StationaryObservationLearnsImuRateResidual)
{
  Samples samples; oc::StepBlockKf filter;
  const auto m = samples.measurement(2, 0, 0, false);
  oc::StepBlockKfResult out;
  for (int i = 0; i < 600; ++i) {
    out = filter.step(m, .1, 1e-6, {}, -.345 * rad);
    ASSERT_TRUE(out.valid);
    EXPECT_LT(std::abs(out.omega), 1 * rad);
  }
  EXPECT_LT(std::abs(out.yaw), .1 * rad);
  EXPECT_NEAR(out.omega, .345 * rad, .01 * rad);
}

TEST(StepBlockKf, ImuOnOffPreservesRateContinuity)
{
  Samples samples; oc::StepBlockKf filter;
  const auto m = samples.measurement(2, 0, 0, false);
  filter.step(m, .1, 1e-6);
  oc::StepBlockIcpResult missing;
  const auto on = filter.step(missing, .1, 1e-6, {}, -.4);
  EXPECT_NEAR(on.yaw, 0, 1e-12);
  EXPECT_NEAR(on.omega, .4, 1e-12);
  const auto off = filter.step(missing, .1, 1e-6);
  EXPECT_NEAR(off.yaw, 0, 1e-12);
  EXPECT_NEAR(off.omega, 0, 1e-12);
}

TEST(StepBlockKf, ImuResidualNoiseValidationAndNoImuParity)
{
  oc::StepBlockKfParams quiet, normal;
  normal.imu_rate_bias_std = 500;
  quiet.imu_rate_bias_std = .5;
  ASSERT_TRUE(quiet.valid());
  quiet.imu_rate_bias_std = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(quiet.valid());
  quiet.imu_rate_bias_std = -.5;
  EXPECT_FALSE(quiet.valid());
  quiet.imu_rate_bias_std = .5;
  Samples samples; oc::StepBlockKf a, b;
  for (int i = 0; i < 100; ++i) {
    const auto m = samples.measurement(2, 0, i * .003);
    const auto x = a.step(m, .1, 1e-6, quiet);
    const auto y = b.step(m, .1, 1e-6, normal);
    EXPECT_DOUBLE_EQ(x.yaw, y.yaw); EXPECT_DOUBLE_EQ(x.omega, y.omega);
    EXPECT_TRUE(x.pose_cov == y.pose_cov); EXPECT_TRUE(x.twist_cov == y.twist_cov);
    EXPECT_EQ(x.rejected, y.rejected);
  }
}

// The target turns at a steady 30 deg/s and its own IMU reports that rate. With the tight residual
// noise the KF must follow without lag, report the full rate, and keep the residual near zero.
TEST(StepBlockKf, AgentYawRateFollowsTurnWithoutLag)
{
  Samples samples; oc::StepBlockKf with, without; oc::StepBlockKfParams params;
  params.imu_rate_bias_std = 30; params.agent_rate_bias_std = .5; params.alpha_std = 200; params.admission_alpha_std = 200;
  const double rate = 30 * rad;
  std::vector<double> err_with, err_without; oc::StepBlockKfResult a, b;
  for (int i = 0; i < 200; ++i) {
    const double truth = oc::stepKfWrap(i * .1 * rate);
    const auto m = samples.measurement(2, 0, truth);
    a = with.step(m, .1, 1e-6, params, 0.0, rate);
    b = without.step(m, .1, 1e-6, params, 0.0);
    if (i >= 50) {
      err_with.push_back(oc::stepKfWrap(a.yaw - truth)); err_without.push_back(oc::stepKfWrap(b.yaw - truth));
    }
  }
  EXPECT_LT(std::abs(mean(err_with)), .3 * rad);
  EXPECT_LT(stddev(err_with), stddev(err_without));     // the gyro carries the turn, so less ICP noise gets through
  EXPECT_LT(stddev(err_with), .5 * rad);
  EXPECT_NEAR(a.omega, rate, 1.5 * rad);                 // reported rate includes the agent's
  EXPECT_FALSE(a.stationary);
}

// The IMU link drops and comes back while the target keeps turning: yaw and reported rate stay continuous.
TEST(StepBlockKf, AgentYawRateOnOffPreservesContinuity)
{
  Samples samples; oc::StepBlockKf filter; oc::StepBlockKfParams params;
  params.imu_rate_bias_std = 30; params.agent_rate_bias_std = .5; params.alpha_std = 200; params.admission_alpha_std = 200;
  const double rate = 20 * rad, nan = std::numeric_limits<double>::quiet_NaN();
  oc::StepBlockKfResult out; double worst = 0;
  for (int i = 0; i < 300; ++i) {
    const double truth = oc::stepKfWrap(i * .1 * rate);
    const bool link = i < 100 || i >= 200;
    out = filter.step(samples.measurement(2, 0, truth, false), .1, 1e-6, params, 0.0, link ? rate : nan);
    if (i >= 50) {
      worst = std::max(worst, std::abs(oc::stepKfWrap(out.yaw - truth)));
      EXPECT_NEAR(out.omega, rate, 3 * rad) << "frame " << i;
    }
  }
  EXPECT_LT(worst, 1.0 * rad);
}

TEST(StepBlockKf, AgentRateNoiseValidation)
{
  oc::StepBlockKfParams p; EXPECT_TRUE(p.valid());
  p.agent_rate_bias_std = std::numeric_limits<double>::quiet_NaN(); EXPECT_FALSE(p.valid());
  p.agent_rate_bias_std = -.5; EXPECT_FALSE(p.valid());
}

// A target standing still in the world, seen from a sensor that drives and turns, with a usable
// measurement only every fourth scan: with the sensor's own motion given, the estimate stays on
// the target between measurements and its velocity (over ground) stays near zero.
TEST(StepBlockKf, EgoMotionKeepsStillTargetStill)
{
  for (const bool with_ego : {true, false}) {
    Samples samples; oc::StepBlockKf filter; oc::StepBlockKfParams params; params.reset_frames = 30;
    const Eigen::Vector2d target(2.0, 0.5);
    double sx = 0, sy = 0, syaw = 0, worst = 0, worst_speed = 0;
    for (int i = 0; i < 200; ++i) {
      const double v = 0.3, w = 25 * rad, dt = 0.1;
      const Eigen::Vector3d ego(v * dt, 0.0, w * dt);          // in the previous axes
      sx += std::cos(syaw) * v * dt; sy += std::sin(syaw) * v * dt; syaw += w * dt;
      const double c = std::cos(syaw), s = std::sin(syaw);
      const Eigen::Vector2d rel(c * (target.x() - sx) + s * (target.y() - sy), -s * (target.x() - sx) + c * (target.y() - sy));
      auto m = samples.measurement(rel.x(), rel.y(), oc::stepKfWrap(-syaw));
      m.valid = i % 4 == 0;
      const auto out = filter.step(m, dt, 1e-6, params, -w, std::numeric_limits<double>::quiet_NaN(), with_ego ? &ego : nullptr);
      if (with_ego) {ASSERT_TRUE(out.valid);}
      if (!out.valid) {worst = 1; continue;}   // lost the target altogether
      if (i >= 20) {
        worst = std::max(worst, (out.t.head<2>() - rel).norm());
        worst_speed = std::max(worst_speed, std::hypot(out.vx, out.vy));
      }
    }
    if (with_ego) {EXPECT_LT(worst, 0.005); EXPECT_LT(worst_speed, 0.02);} else {EXPECT_GT(worst, 0.03);}
  }
}
