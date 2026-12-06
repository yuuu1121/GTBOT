#include <gtest/gtest.h>
#include "ouster_cluster/imu_leveling.hpp"

namespace oc = ouster_cluster;
namespace
{
sensor_msgs::msg::Imu sample(double t, Eigen::Vector3d a, Eigen::Vector3d w = Eigen::Vector3d::Zero())
{
  sensor_msgs::msg::Imu m;
  m.header.stamp.sec = static_cast<int>(t);
  m.header.stamp.nanosec = static_cast<unsigned>((t - m.header.stamp.sec) * 1e9);
  // Synthetic inputs are in lidar coordinates; IMU x/y are reversed.
  m.linear_acceleration.x = -a.x(); m.linear_acceleration.y = -a.y(); m.linear_acceleration.z = a.z();
  m.angular_velocity.x = -w.x(); m.angular_velocity.y = -w.y(); m.angular_velocity.z = w.z();
  return m;
}
Eigen::Matrix3d attitude(double r, double p)
{return (Eigen::AngleAxisd(p, Eigen::Vector3d::UnitY()) * Eigen::AngleAxisd(r, Eigen::Vector3d::UnitX())).toRotationMatrix();}
}
TEST(ImuLeveling, StaticTiltAndFrameSigns)
{
  oc::ImuLevelFilter f;
  f.add(sample(1, {0, 0, 9.81}));
  EXPECT_DOUBLE_EQ(f.at(1).roll, 0); EXPECT_DOUBLE_EQ(f.at(1).pitch, 0);
  oc::ImuLevelFilter tilted;
  tilted.add(sample(1, attitude(.2, -.15).transpose() * Eigen::Vector3d(0, 0, 9.81)));
  EXPECT_NEAR(tilted.at(1).roll, .2, 1e-10); EXPECT_NEAR(tilted.at(1).pitch, -.15, 1e-10);
  EXPECT_TRUE(tilted.metadata(R"({"lidar_intrinsics":{"lidar_to_sensor_transform":[-1,0,0,0,0,-1,0,0,0,0,1,38,0,0,0,1]},"imu_intrinsics":{"imu_to_sensor_transform":[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1]}})"));
  EXPECT_TRUE(tilted.at(1).valid);
  EXPECT_FALSE(tilted.metadata("{}"));
}
TEST(ImuLeveling, GyroPropagationAndCorrection)
{
  oc::ImuLevelFilter f;
  f.add(sample(0, {0, 0, 9.81}, {.2, 0, 0}));
  for (int i = 1; i <= 100; ++i) {f.add(sample(i * .01, {0, 0, 0}, {.2, 0, 0}));}
  EXPECT_NEAR(f.at(1).roll, .2, 1e-8);
  for (int i = 101; i <= 600; ++i) {f.add(sample(i * .01, {0, 0, 9.81}));}
  EXPECT_NEAR(f.at(6).roll, 0, 1e-4);
}
TEST(ImuLeveling, InterpolationStalenessAndNoExtrapolation)
{
  oc::ImuLevelFilter f(0, .5);
  f.add(sample(1, {0, 0, 9.81}));
  f.add(sample(1.1, attitude(.2, .1).transpose() * Eigen::Vector3d(0, 0, 9.81)));
  EXPECT_NEAR(f.at(1.05).roll, .1, 1e-8);
  EXPECT_NEAR(f.at(1.05).pitch, .05, 1e-8);
  EXPECT_NEAR(f.at(1.5).roll, .2, 1e-8);
  EXPECT_FALSE(f.at(1.7).valid); EXPECT_FALSE(f.at(.9).valid);
  f.add(sample(2, {0, 0, 9.81}));
  EXPECT_FALSE(f.at(1.8).valid); EXPECT_NEAR(f.at(2).roll, 0, 1e-10);
}
TEST(ImuLeveling, OrganizedFieldsPaddingZerosAndEndian)
{
  for (bool big : {false, true}) {
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.width = 2; cloud.height = 2; cloud.point_step = 16; cloud.row_step = 36;
    cloud.is_bigendian = big; cloud.header.frame_id = "os_lidar";
    cloud.data.assign(72, 0xab);
    for (int k = 0; k < 3; ++k) {
      sensor_msgs::msg::PointField f;
      f.name = std::array<std::string, 3>{"x", "y", "z"}[k]; f.offset = k * 4;
      f.datatype = f.FLOAT32; f.count = 1; cloud.fields.push_back(f);
    }
    const Eigen::Vector3f desired(1, 2, 3);
    const Eigen::Vector3f tilted = (attitude(.2, -.15).transpose() * desired.cast<double>()).cast<float>();
    for (int i = 0; i < 4; ++i) {for (int k = 0; k < 3; ++k) {
      float v = i == 0 ? 0 : tilted[k]; std::array<uint8_t, 4> b;
      std::memcpy(b.data(), &v, 4); if (big) {std::reverse(b.begin(), b.end());}
      std::memcpy(cloud.data.data() + (i / 2) * 36 + (i % 2) * 16 + k * 4, b.data(), 4);
    }}
    const auto leveled = oc::levelCloud(cloud, .2, -.15);
    EXPECT_EQ(leveled.width, cloud.width); EXPECT_EQ(leveled.height, cloud.height);
    EXPECT_EQ(leveled.row_step, cloud.row_step); EXPECT_EQ(leveled.fields, cloud.fields);
    EXPECT_EQ(leveled.header, cloud.header); EXPECT_EQ(leveled.is_bigendian, big);
    for (int i = 0; i < 4; ++i) {for (int k = 0; k < 3; ++k) {
      std::array<uint8_t, 4> b; float v;
      std::memcpy(b.data(), leveled.data.data() + (i / 2) * 36 + (i % 2) * 16 + k * 4, 4);
      if (big) {std::reverse(b.begin(), b.end());} std::memcpy(&v, b.data(), 4);
      EXPECT_NEAR(v, i == 0 ? 0 : desired[k], 1e-6);
    }}
    for (int i = 0; i < 72; ++i) {
      if (i % 36 >= 32 || i % 36 % 16 >= 12) {EXPECT_EQ(leveled.data[i], cloud.data[i]);}
    }
  }
}

TEST(ImuLeveling, TargetYawRateHasOppositeSensorSign)
{
  oc::ImuLevelFilter f;
  for (int i = 0; i <= 100; ++i) {f.add(sample(i * .01, {0, 0, 9.81}, {0, 0, .3}));}
  EXPECT_NEAR(f.targetYawRate(.8, .9), -.3, 1e-9);
  EXPECT_NEAR(f.at(1).roll, 0, 1e-12);
  EXPECT_NEAR(f.at(1).pitch, 0, 1e-12);
  EXPECT_TRUE(std::isnan(f.targetYawRate(1, 2)));
}

TEST(ImuLeveling, StartupBiasAndSlowTiltBiasConverge)
{
  oc::ImuLevelFilter f(2);
  const Eigen::Vector3d bias(.2 * M_PI / 180, -.15 * M_PI / 180, .345 * M_PI / 180);
  for (int i = 0; i <= 2000; ++i) {f.add(sample(i * .01, {0, 0, 9.81}, bias));}
  EXPECT_NEAR(f.at(20).roll, 0, .01 * M_PI / 180);
  EXPECT_NEAR(f.at(20).pitch, 0, .01 * M_PI / 180);
  EXPECT_NEAR(f.targetYawRate(19.8, 19.9), 0, .001 * M_PI / 180);
  // A new transverse bias after calibration must decay, not receive positive feedback.
  for (int i = 2001; i <= 32000; ++i) {
    f.add(sample(i * .01, {0, 0, 9.81}, bias + Eigen::Vector3d(.002, 0, 0)));
  }
  EXPECT_NEAR(f.at(320).roll, 0, .005 * M_PI / 180);
}

TEST(ImuLeveling, TimeRewindResetsAndDuplicateOrSmallReorderingIsIgnored)
{
  oc::ImuLevelFilter f(0);
  f.add(sample(10, {0, 0, 9.81}, {0, 0, .2}));
  f.add(sample(10.1, {0, 0, 9.81}, {0, 0, .2}));
  const auto before = f.at(10.1);
  f.add(sample(10.1, {1, 2, 3}));
  f.add(sample(10.0, {1, 2, 3}));
  EXPECT_DOUBLE_EQ(f.at(10.1).roll, before.roll);
  EXPECT_DOUBLE_EQ(f.at(10.1).sensor_yaw, before.sensor_yaw);
  f.add(sample(1, attitude(.2, -.1).transpose() * Eigen::Vector3d(0, 0, 9.81)));
  ASSERT_TRUE(f.at(1).valid);
  EXPECT_NEAR(f.at(1).roll, .2, 1e-10);
  EXPECT_NEAR(f.at(1).pitch, -.1, 1e-10);
  EXPECT_DOUBLE_EQ(f.at(1).sensor_yaw, 0);
  EXPECT_FALSE(f.at(10.1).valid);
}

TEST(ImuLeveling, NonDiagonalMetadataComposition)
{
  oc::ImuLevelFilter f;
  // lidar R_x(90), IMU R_z(90): lidar^T * imu, not imu * lidar^T.
  ASSERT_TRUE(f.metadata(R"({"lidar_to_sensor_transform":[1,0,0,0,0,0,-1,0,0,1,0,0,0,0,0,1],"imu_to_sensor_transform":[0,-1,0,0,1,0,0,0,0,0,1,0,0,0,0,1]})"));
  sensor_msgs::msg::Imu m; m.header.stamp.sec = 1;
  m.linear_acceleration.x = 9.81;
  f.add(m);
  EXPECT_NEAR(std::abs(f.at(1).roll), M_PI, 1e-12);
  EXPECT_NEAR(f.at(1).pitch, 0, 1e-12);
}

TEST(ImuLeveling, NaNPointBytesArePreserved)
{
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.width = cloud.height = 1; cloud.point_step = cloud.row_step = 12;
  cloud.data.resize(12);
  for (int k = 0; k < 3; ++k) {
    sensor_msgs::msg::PointField f; f.name = std::array<std::string, 3>{"x", "y", "z"}[k];
    f.offset = k * 4; f.datatype = f.FLOAT32; f.count = 1; cloud.fields.push_back(f);
    float v = k == 1 ? std::numeric_limits<float>::quiet_NaN() : 2;
    std::memcpy(cloud.data.data() + k * 4, &v, 4);
  }
  EXPECT_EQ(oc::levelCloud(cloud, .2, -.3).data, cloud.data);
}

TEST(ImuLeveling, BiasNeedsContinuousQuietGravityAndZOnlyUpdatesAtRest)
{
  oc::ImuLevelFilter f(2);
  for (int i = 0; i <= 200; ++i) {
    f.add(sample(i * .01, {0, 0, 12}, {0, 0, .005}));
  }
  EXPECT_NEAR(f.targetYawRate(1.8, 1.9), -.005, 1e-10);
  for (int i = 201; i <= 250; ++i) {f.add(sample(i * .01, {0, 0, 9.81}, {0, 0, .005}));}
  f.add(sample(2.51, {0, 0, 9.81}, {0, 0, .1}));
  for (int i = 252; i <= 330; ++i) {f.add(sample(i * .01, {0, 0, 9.81}, {0, 0, .005}));}
  EXPECT_NEAR(f.targetYawRate(3.1, 3.2), -.005, 1e-10);
  for (int i = 331; i <= 500; ++i) {f.add(sample(i * .01, {0, 0, 9.81}, {0, 0, .005}));}
  EXPECT_NEAR(f.targetYawRate(4.8, 4.9), 0, 1e-10);
  // Disturbed acceleration must not teach the filter a changed z bias.
  for (int i = 501; i <= 700; ++i) {f.add(sample(i * .01, {0, 0, 12}, {0, 0, .008}));}
  EXPECT_NEAR(f.targetYawRate(6.8, 6.9), -.003, 1e-10);
  for (int i = 701; i <= 900; ++i) {f.add(sample(i * .01, {0, 0, 9.81}, {0, 0, .008}));}
  EXPECT_NEAR(f.targetYawRate(8.8, 8.9), 0, 1e-10);
}
