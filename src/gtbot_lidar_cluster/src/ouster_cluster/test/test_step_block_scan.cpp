// The one-pass reader must give bit for bit what leveling the message and then reading it gives.
#include <gtest/gtest.h>

#include <cstring>
#include <limits>
#include <random>

#include "ouster_cluster/step_block_scan.hpp"

namespace oc = ouster_cluster;

namespace
{
sensor_msgs::msg::PointCloud2 scan(bool big_endian, std::size_t row_padding)
{
  sensor_msgs::msg::PointCloud2 m;
  m.width = 512; m.height = 16; m.point_step = 24; m.row_step = m.width * m.point_step + row_padding;
  m.is_bigendian = big_endian; m.header.frame_id = "os_lidar"; m.data.resize(m.row_step * m.height);
  for (const auto & [name, offset, type] : {std::tuple{"x", 0, 7}, {"y", 4, 7}, {"z", 8, 7}, {"reflectivity", 16, 4}}) {
    sensor_msgs::msg::PointField f; f.name = name; f.offset = offset; f.datatype = type; f.count = 1;
    m.fields.push_back(f);
  }
  std::mt19937 rng(7); std::uniform_real_distribution<float> xy(-4, 4), z(-1, 1);
  const auto put = [&](std::size_t at, const auto value) {
      std::array<uint8_t, sizeof(value)> b; std::memcpy(b.data(), &value, b.size());
      if (big_endian) {std::reverse(b.begin(), b.end());}
      std::copy(b.begin(), b.end(), m.data.begin() + at);
    };
  for (std::size_t i = 0; i < m.width * m.height; ++i) {
    const std::size_t at = i / m.width * m.row_step + i % m.width * m.point_step;
    float p[3] = {xy(rng), xy(rng), z(rng)};
    if (i % 11 == 0) {p[0] = p[1] = p[2] = 0;}
    if (i % 13 == 0) {p[i % 3] = std::numeric_limits<float>::quiet_NaN();}
    for (int k = 0; k < 3; ++k) {put(at + 4 * k, p[k]);}
    put(at + 16, static_cast<uint16_t>(i));
  }
  return m;
}

template<class T>
bool sameBits(const std::vector<T> & a, const std::vector<T> & b)
{
  return a.size() == b.size() && std::memcmp(a.data(), b.data(), a.size() * sizeof(T)) == 0;
}
}  // namespace

TEST(StepBlockScan, OnePassMatchesLevelingTheMessageFirst)
{
  oc::ImuLevel level; level.roll = 0.037; level.pitch = -0.052;
  for (const bool big : {false, true}) {for (const std::size_t padding : {0, 12}) {
    for (const bool valid : {false, true}) {for (const bool level_msg : {false, true}) {
      SCOPED_TRACE(testing::Message() << "big=" << big << " padding=" << padding << " valid=" << valid << " msg=" << level_msg);
      level.valid = valid;
      const auto raw = scan(big, padding);
      const auto leveled = valid ? oc::levelCloud(raw, level.roll, level.pitch) : raw;
      const auto expected = oc::organizedFromMsg(leveled);
      auto msg = raw;
      const auto cloud = oc::organizedScan(msg, level, level_msg);
      ASSERT_EQ(cloud.valid.size(), 512u * 16u);
      EXPECT_EQ(cloud.width, expected.width); EXPECT_EQ(cloud.height, expected.height);
      EXPECT_TRUE(sameBits(cloud.x, expected.x)); EXPECT_TRUE(sameBits(cloud.y, expected.y));
      EXPECT_TRUE(sameBits(cloud.z, expected.z)); EXPECT_TRUE(sameBits(cloud.refl, expected.refl));
      EXPECT_TRUE(sameBits(cloud.range, expected.range)); EXPECT_TRUE(sameBits(cloud.valid, expected.valid));
      if (level_msg) {EXPECT_EQ(msg.data, leveled.data);}
      EXPECT_EQ(msg.header, raw.header);
    }}
  }}
}
