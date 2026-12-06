#include <gtest/gtest.h>
#include <cmath>
#include "ouster_cluster/agent_imu.hpp"

namespace oc = ouster_cluster;
namespace
{
constexpr double rad = M_PI / 180.0;
void addYaw(oc::AgentYawHistory & h, double t, double yaw) {h.add(t, 0, 0, std::sin(yaw / 2), std::cos(yaw / 2));}
}

TEST(AgentYawHistory, ConstantRateAcrossWrap)
{
  oc::AgentYawHistory h;
  for (int i = 0; i <= 300; ++i) {addYaw(h, 100 + i * .01, 170 * rad + i * .01 * 40 * rad);}   // crosses +-180 deg
  EXPECT_NEAR(h.rate(101.003, 101.103), 40 * rad, 1e-6);
  EXPECT_NEAR(h.rate(102.5, 102.6), 40 * rad, 1e-6);
}

TEST(AgentYawHistory, NotCoveredIsNaN)
{
  oc::AgentYawHistory h(0.1);
  EXPECT_TRUE(std::isnan(h.rate(1.0, 1.1)));                      // nothing received
  for (int i = 0; i <= 100; ++i) {addYaw(h, 10 + i * .01, 0);}
  EXPECT_TRUE(std::isnan(h.rate(9.9, 10.0)));                     // starts before the history
  EXPECT_TRUE(std::isnan(h.rate(11.2, 11.3)));                    // newest sample too old
  EXPECT_TRUE(std::isnan(h.rate(10.2, 10.2)));                    // empty interval
  EXPECT_NEAR(h.rate(10.95, 11.05), 0, 1e-9);                     // ends 50 ms past the newest sample: still used
}

TEST(AgentYawHistory, GapInsideIntervalIsNaN)
{
  oc::AgentYawHistory h(0.1);
  for (int i = 0; i <= 50; ++i) {addYaw(h, 10 + i * .01, 0);}
  for (int i = 0; i <= 50; ++i) {addYaw(h, 10.8 + i * .01, 0);}   // 0.3 s without samples
  EXPECT_TRUE(std::isnan(h.rate(10.45, 10.85)));
  EXPECT_NEAR(h.rate(10.9, 11.0), 0, 1e-9);
}

TEST(AgentYawHistory, IgnoresOutOfOrderAndBadQuaternion)
{
  oc::AgentYawHistory h;
  for (int i = 0; i <= 50; ++i) {addYaw(h, 10 + i * .01, i * .01 * 10 * rad);}
  addYaw(h, 10.2, 3.0);                                           // late duplicate
  h.add(10.6, 0, 0, 0, 0);                                        // not a rotation
  EXPECT_NEAR(h.rate(10.1, 10.4), 10 * rad, 1e-6);
}

TEST(YawOutlierWindow, MinorityModeIsFlaggedMajorityIsNot)
{
  oc::YawOutlierWindow w;
  int flagged_wrong = 0, flagged_right = 0, wrong = 0, right = 0;
  for (int i = 0; i < 200; ++i) {
    const bool bad = i % 5 == 3 || (i >= 100 && i < 108);          // 20 % singles and a burst of eight
    const double yaw = (bad ? -105.0 : -112.0 + 1.3 * std::sin(i * 1.7)) * rad;
    w.advance(0);
    const bool out = w.outlier(yaw, 4 * rad);
    w.add(yaw);
    if (i < 10) {continue;}
    if (bad) {++wrong; flagged_wrong += out;} else {++right; flagged_right += out;}
  }
  EXPECT_EQ(flagged_wrong, wrong);
  EXPECT_EQ(flagged_right, 0);
}

TEST(YawOutlierWindow, FollowsTurnThroughWrapWithGyroAndRecoversFromWrongStart)
{
  oc::YawOutlierWindow w;
  const double step = 40 * rad * .1;                                // 40 deg/s target
  int flagged = 0;
  for (int i = 0; i < 300; ++i) {
    const double yaw = std::remainder(170 * rad + i * step, 2 * M_PI);
    w.advance(step);
    flagged += w.outlier(yaw, 4 * rad);
    w.add(yaw);
  }
  EXPECT_EQ(flagged, 0);
  oc::YawOutlierWindow start;                                       // first frames in the wrong minimum
  for (int i = 0; i < 5; ++i) {start.advance(0); start.add(-105 * rad);}
  int right_flagged_after = 0;
  for (int i = 0; i < 30; ++i) {
    start.advance(0);
    const bool out = start.outlier(-112 * rad, 4 * rad);
    start.add(-112 * rad);
    if (i >= 6) {right_flagged_after += out;}
  }
  EXPECT_EQ(right_flagged_after, 0);                                // the majority takes over within ~0.6 s
  EXPECT_EQ(start.size(), 30u);
}

TEST(YawOutlierWindow, TooFewSamplesNeverFlags)
{
  oc::YawOutlierWindow w;
  for (int i = 0; i < 4; ++i) {w.add(0); EXPECT_FALSE(w.outlier(1.0, 4 * rad));}
}

TEST(YawOutlierWindow, ReferenceRefusesLongWrongBurstAndRebasesOnlyWhenPersistent)
{
  oc::YawOutlierWindow w;
  double truth = -115 * rad;
  for (int i = 0; i < 40; ++i) {w.advance(0); EXPECT_EQ(w.check(truth, 4 * rad, 50), oc::YawOutlierWindow::kUse); w.setReference(truth);}
  // 4 s a quarter turn off while the block turns at -0.6 deg/s: every frame refused, no re-base
  for (int i = 0; i < 40; ++i) {
    truth += -0.06 * rad; w.advance(-0.06 * rad);
    EXPECT_EQ(w.check(truth + M_PI_2, 4 * rad, 50), oc::YawOutlierWindow::kIgnore) << i;
    w.setReference(w.reference());
  }
  EXPECT_NEAR(w.reference(), truth, 1e-9);
  w.advance(0); EXPECT_EQ(w.check(truth + 1 * rad, 4 * rad, 50), oc::YawOutlierWindow::kUse);
  // reference itself wrong (track started a quarter turn off): the lidar wins after 50 agreeing frames
  oc::YawOutlierWindow start;
  start.setReference(0);
  int rebased_at = -1;
  for (int i = 0; i < 80 && rebased_at < 0; ++i) {
    start.advance(0);
    if (start.check(M_PI_2, 4 * rad, 50) == oc::YawOutlierWindow::kRebase) {rebased_at = i;}
  }
  EXPECT_GE(rebased_at, 49); EXPECT_LE(rebased_at, 60);
  EXPECT_FALSE(start.haveReference());
}

TEST(QuadrantAnchor, QuarterTurnErrorsAreTurnedBack)
{
  ouster_cluster::QuadrantAnchor anchor;
  const double rate = 0.2;                       // rad per scan, the gyros report it exactly
  double truth = 1.0;
  for (int i = 0; i < 200; ++i) {
    anchor.advance(rate); truth += rate;
    const bool wrong = i > 20 && i % 3 == 0;     // a third of the yaws a quarter turn off
    const double out = anchor.apply(std::remainder(truth + (wrong ? M_PI_2 : 0.0) + 0.02 * ((i % 5) - 2), 2 * M_PI));
    if (i >= 8) {EXPECT_LT(std::abs(std::remainder(out - truth, 2 * M_PI)), 0.1) << i;}
  }
}

TEST(QuadrantAnchor, StartsFromTheMajorityOfTheFirstScans)
{
  ouster_cluster::QuadrantAnchor anchor;
  bool rebased = false;
  double out = 0;
  for (int i = 0; i < 12; ++i) {
    anchor.advance(0.0);
    out = anchor.apply(i == 0 || i == 3 ? 0.5 + M_PI_2 : 0.5, nullptr, &rebased);   // first scan is wrong
  }
  EXPECT_TRUE(anchor.active());
  EXPECT_NEAR(out, 0.5, 0.05);
  anchor.advance(0.0);
  EXPECT_NEAR(anchor.apply(0.5 + M_PI_2), 0.5, 0.05);
}

TEST(QuadrantAnchor, LongSpellOfWrongFacingDoesNotMoveItButLidarWinsEventually)
{
  ouster_cluster::QuadrantAnchor anchor;
  for (int i = 0; i < 20; ++i) {anchor.advance(0.0); anchor.apply(0.3);}
  int turns = 0; bool rebased = false, any = false;
  for (int i = 0; i < 50; ++i) {                 // 5 s of quarter-turn errors: held
    anchor.advance(0.0);
    EXPECT_NEAR(anchor.apply(0.3 - M_PI_2, &turns, &rebased), 0.3, 0.05);
    EXPECT_FALSE(rebased);
  }
  double out = 0;
  for (int i = 0; i < 100; ++i) {                // it never comes back: the lidar wins
    anchor.advance(0.0); out = anchor.apply(0.3 - M_PI_2, &turns, &rebased); any = any || rebased;
  }
  EXPECT_TRUE(any);
  EXPECT_NEAR(out, 0.3 - M_PI_2, 0.05);
}
