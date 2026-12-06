#include <gtest/gtest.h>
#include "ouster_cluster/step_block_photo.hpp"

namespace oc = ouster_cluster;

// Ray/square intersections supply geometry independently of the estimator's
// segmentation. Only the signal edges are convolved with the specified PSF.
static sensor_msgs::msg::PointCloud2 synthetic(double yaw, bool flat = false,
  double angular_step = .001, bool reverse = false)
{
  sensor_msgs::msg::PointCloud2 msg;
  msg.width = 512; msg.height = 2; msg.point_step = 16;
  msg.row_step = msg.width * msg.point_step + 16;
  msg.data.resize(msg.row_step * msg.height);
  for (const auto & name : {"x", "y", "z", "intensity"}) {
    sensor_msgs::msg::PointField f;
    f.name = name; f.offset = msg.fields.size() * 4;
    f.datatype = sensor_msgs::msg::PointField::FLOAT32; f.count = 1;
    msg.fields.push_back(f);
  }
  const double center_x = 1.5, h = .0575, co = std::cos(yaw), si = std::sin(yaw);
  const std::array<double, 2> origin{-center_x * co, center_x * si};
  std::array<double, 2> amplitudes{};
  for (int ax = 0; ax < 2; ++ax) {
    const double b = (origin[ax] > 0 ? 1 : -1) * h;
    const double mx = center_x + (ax == 0 ? b * co : -b * si), my = ax == 0 ? b * si : b * co;
    const double mu = std::abs(ax == 0 ? mx * co + my * si : -mx * si + my * co) / std::hypot(mx, my);
    amplitudes[ax] = flat ? 1500 : 2492.866994532179 * std::pow(mu, .5897309991087957);
  }
  for (uint32_t row = 0; row < msg.height; ++row) {
    std::vector<int> axes(msg.width, -1);
    std::vector<std::array<float, 3>> xyz(msg.width);
    for (uint32_t c = 0; c < msg.width; ++c) {
      const double az = (static_cast<double>(c) - 256 + row * .2) * angular_step * (reverse ? -1 : 1);
      const double dx = std::cos(az), dy = std::sin(az);
      const std::array<double, 2> dir{dx * co + dy * si, -dx * si + dy * co};
      double hit = 3;
      for (int ax = 0; ax < 2; ++ax) {for (int sg : {-1, 1}) {
        const double t = (sg * h - origin[ax]) / dir[ax];
        if (t > 0 && t < hit && std::abs(origin[1 - ax] + t * dir[1 - ax]) <= h) {
          hit = t; axes[c] = ax;
        }
      }}
      xyz[c] = {static_cast<float>(hit * dx), static_cast<float>(hit * dy), .05f};
    }
    std::vector<double> edges, changes;
    double previous = 30;
    for (uint32_t c = 0; c < msg.width; ++c) {
      const double signal = axes[c] < 0 ? 30 : amplitudes[axes[c]];
      if (signal != previous) {edges.push_back(c - .5); changes.push_back(signal - previous);}
      previous = signal;
    }
    for (uint32_t c = 0; c < msg.width; ++c) {
      double signal = 30;
      for (std::size_t j = 0; j < edges.size(); ++j) {
        signal += changes[j] * .5 * std::erfc(-(c - edges[j]) / (.5 * std::sqrt(2.0)));
      }
      std::array<float, 4> p{xyz[c][0], xyz[c][1], xyz[c][2], static_cast<float>(signal)};
      std::memcpy(msg.data.data() + row * msg.row_step + c * msg.point_step, p.data(), 16);
    }
  }
  return msg;
}

TEST(StepBlockPhoto, RecoversKnownYaw)
{
  for (bool reverse : {false, true}) {
    const double yaw = -30 * M_PI / 180;
    const auto r = oc::estimatePhotoYaw(synthetic(yaw, false, .001, reverse), 1.5, 0, 0, yaw + .03);
    ASSERT_TRUE(r.valid) << r.reason;
    EXPECT_NEAR(r.yaw_rad, yaw, .05 * M_PI / 180);
    EXPECT_EQ(r.n_rows, 2);
    EXPECT_GE(r.w1, 10); EXPECT_GE(r.w2, 10);
  }
}

TEST(StepBlockPhoto, KeepsSeedFaceSigns)
{
  const double yaw = 115.2 * M_PI / 180;
  const auto r = oc::estimatePhotoYaw(synthetic(yaw), 1.5, 0, 0, 99.9 * M_PI / 180);
  ASSERT_TRUE(r.valid) << r.reason;
  EXPECT_NEAR(r.yaw_rad, yaw, .05 * M_PI / 180);
  const auto expected = oc::step_photo::segments(1.5, 0, yaw);
  const auto actual = oc::step_photo::segments(1.5, 0, r.yaw_rad);
  ASSERT_EQ(actual.size(), expected.size());
  for (std::size_t i = 0; i < expected.size(); ++i) {EXPECT_EQ(actual[i].sign, expected[i].sign);}
}

TEST(StepBlockPhoto, SingleLevelIsInvalid)
{
  const auto r = oc::estimatePhotoYaw(synthetic(-.5, true), 1.5, 0, 0, -.5);
  EXPECT_FALSE(r.valid); EXPECT_EQ(r.reason, "no_step");
}

TEST(StepBlockPhoto, NarrowFaceIsInvalidAtTenColumns)
{
  std::vector<double> c, s;
  for (int i = 0; i < 36; ++i) {
    c.push_back(i);
    auto step = [&](double edge) {return .5 * std::erfc(-(i - edge) / (.5 * std::sqrt(2.0)));};
    s.push_back(30 + 1970 * step(3.5) - 1000 * step(11.5) - 970 * step(31.5));
  }
  oc::PhotoParams p;
  auto r = oc::step_photo::segment(c, s, 3.5, 31.5, p);
  EXPECT_FALSE(r.valid); EXPECT_EQ(r.reason, "short_faces");
  p.min_face_cols = 6;
  r = oc::step_photo::segment(c, s, 3.5, 31.5, p);
  EXPECT_TRUE(r.valid) << r.reason;
}

TEST(StepBlockPhoto, DisabledAndMalformedCloud)
{
  oc::PhotoParams p; p.enable = false;
  EXPECT_EQ(oc::estimatePhotoYaw(sensor_msgs::msg::PointCloud2{}, 1.5, 0, 0, -.5, p).reason, "disabled");
  p.enable = true;
  EXPECT_EQ(oc::estimatePhotoYaw(sensor_msgs::msg::PointCloud2{}, 1.5, 0, 0, -.5, p).reason, "invalid_cloud");
  auto msg = synthetic(-.5); msg.fields.pop_back();
  EXPECT_EQ(oc::estimatePhotoYaw(msg, 1.5, 0, 0, -.5).reason, "invalid_cloud");
  msg = synthetic(-.5); msg.height = 1;
  EXPECT_EQ(oc::estimatePhotoYaw(msg, 1.5, 0, 0, -.5).reason, "invalid_cloud");
  msg = synthetic(-.5); msg.data.pop_back();
  EXPECT_EQ(oc::estimatePhotoYaw(msg, 1.5, 0, 0, -.5).reason, "invalid_cloud");
}

TEST(StepBlockPhoto, LinearRampIsNotAStep)
{
  std::vector<double> c, s;
  for (int i = 0; i < 66; ++i) {
    c.push_back(i);
    const double a = .5 * std::erfc(-(i - 3.5) / (.5 * std::sqrt(2.0)));
    const double b = .5 * std::erfc(-(i - 61.5) / (.5 * std::sqrt(2.0)));
    s.push_back(30 + (1500 + 15 * (i - 32.5) - 30) * (a - b));
  }
  const auto r = oc::step_photo::segment(c, s, 3.5, 61.5, oc::PhotoParams{});
  EXPECT_FALSE(r.valid); EXPECT_EQ(r.reason, "no_step");
}

TEST(StepBlockPhoto, SeamCrossingRowIsRejected)
{
  auto msg = synthetic(-.5);
  for (uint32_t row = 0; row < msg.height; ++row) {
    auto begin = msg.data.begin() + row * msg.row_step;
    std::rotate(begin, begin + msg.width / 2 * msg.point_step, begin + msg.width * msg.point_step);
  }
  const auto r = oc::estimatePhotoYaw(msg, 1.5, 0, 0, -.5);
  EXPECT_FALSE(r.valid); EXPECT_EQ(r.reason, "short_roi");
}

TEST(StepBlockPhoto, WrapsYawIntoPrincipalInterval)
{
  const double yaw = -.5;
  const auto r = oc::estimatePhotoYaw(synthetic(yaw), 1.5, 0, 0, yaw + 2 * M_PI);
  ASSERT_TRUE(r.valid) << r.reason;
  EXPECT_GT(r.yaw_rad, -M_PI); EXPECT_LE(r.yaw_rad, M_PI);
  EXPECT_NEAR(r.yaw_rad, yaw, .05 * M_PI / 180);
}
