// The lidar message as the arrays the detector reads, leveled on the way. Shared by the node and the bag tool.
#ifndef OUSTER_CLUSTER__STEP_BLOCK_SCAN_HPP_
#define OUSTER_CLUSTER__STEP_BLOCK_SCAN_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <utility>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include "ouster_cluster/imu_leveling.hpp"
#include "ouster_cluster/ouster_convert.hpp"
#include "ouster_cluster/step_block_detect.hpp"

namespace ouster_cluster
{

// Preserve row/column indices, including NaNs and zero returns. Iterators use
// field-matched types; padded rows are packed before constructing iterators.
// rotation (from levelRotation) is applied to each point on the way.
inline OrganizedCloud organizedFromMsg(
  const sensor_msgs::msg::PointCloud2 & msg, const Eigen::Matrix3f * rotation = nullptr)
{
  OrganizedCloud out;
  using Field = sensor_msgs::msg::PointField;
  if (fieldDatatype(msg, "x") != Field::FLOAT32 ||
    fieldDatatype(msg, "y") != Field::FLOAT32 ||
    fieldDatatype(msg, "z") != Field::FLOAT32 ||
    fieldDatatype(msg, "reflectivity") != Field::UINT16 ||
    msg.width == 0 || msg.height == 0 || msg.point_step == 0)
  {
    return out;
  }
  const std::size_t row_bytes = static_cast<std::size_t>(msg.width) * msg.point_step;
  if (msg.row_step < row_bytes ||
    static_cast<std::size_t>(msg.row_step) * msg.height > msg.data.size())
  {
    return out;
  }
  for (const auto & field : msg.fields) {
    if ((field.name == "x" || field.name == "y" || field.name == "z") &&
      static_cast<std::size_t>(field.offset) + sizeof(float) > msg.point_step)
    {
      return out;
    }
    if (field.name == "reflectivity" &&
      static_cast<std::size_t>(field.offset) + sizeof(uint16_t) > msg.point_step)
    {
      return out;
    }
  }
  sensor_msgs::msg::PointCloud2 packed;
  const sensor_msgs::msg::PointCloud2 * source = &msg;
  const uint16_t endian_probe = 1;
  const bool host_big = *reinterpret_cast<const uint8_t *>(&endian_probe) == 0;
  if (msg.row_step != row_bytes || msg.is_bigendian != host_big) {
    packed = msg;
    packed.row_step = static_cast<uint32_t>(row_bytes);
    packed.data.resize(row_bytes * msg.height);
    for (std::size_t row = 0; row < msg.height; ++row) {
      std::copy_n(msg.data.begin() + row * msg.row_step, row_bytes,
        packed.data.begin() + row * row_bytes);
    }
    if (msg.is_bigendian != host_big) {
      for (std::size_t i = 0; i < static_cast<std::size_t>(msg.width) * msg.height; ++i) {
        for (const auto & field : msg.fields) {
          const std::size_t bytes = field.name == "reflectivity" ? 2 :
            ((field.name == "x" || field.name == "y" || field.name == "z") ? 4 : 0);
          if (bytes != 0) {
            auto first = packed.data.begin() + i * msg.point_step + field.offset;
            std::reverse(first, first + bytes);
          }
        }
      }
      packed.is_bigendian = host_big;
    }
    source = &packed;
  }
  out.width = static_cast<int>(msg.width);
  out.height = static_cast<int>(msg.height);
  const std::size_t n = static_cast<std::size_t>(msg.width) * msg.height;
  out.x.resize(n); out.y.resize(n); out.z.resize(n);
  out.refl.resize(n); out.range.resize(n); out.valid.resize(n);
  sensor_msgs::PointCloud2ConstIterator<float> x(*source, "x"), y(*source, "y"),
    z(*source, "z");
  sensor_msgs::PointCloud2ConstIterator<uint16_t> refl(*source, "reflectivity");
  for (std::size_t i = 0; i < n; ++i, ++x, ++y, ++z, ++refl) {
    float px = *x, py = *y, pz = *z;
    if (rotation) {levelPoint(*rotation, px, py, pz);}
    out.x[i] = px; out.y[i] = py; out.z[i] = pz;
    out.refl[i] = static_cast<float>(*refl);
    out.range[i] = std::sqrt(px * px + py * py + pz * pz);
    out.valid[i] = std::isfinite(px) && std::isfinite(py) && std::isfinite(pz) &&
      out.range[i] > 0.0f;
  }
  return out;
}

// One pass over the scan: the arrays are bit for bit those of organizedFromMsg(levelCloud(msg)), and msg keeps its
// raw points. level_msg: the caller reads the points of msg too (photo yaw), so msg is leveled first, in two passes.
inline OrganizedCloud organizedScan(sensor_msgs::msg::PointCloud2 & msg, const ImuLevel & level, bool level_msg)
{
  if (!level.valid) {return organizedFromMsg(msg);}
  const uint16_t probe = 1;
  const bool host_big = *reinterpret_cast<const uint8_t *>(&probe) == 0;
  // levelCloud rotates byte-swapped points through Eigen, which may round differently from levelPoint.
  if (level_msg || msg.is_bigendian != host_big) {
    msg = levelCloud(std::move(msg), level.roll, level.pitch);
    return organizedFromMsg(msg);
  }
  const auto rotation = levelRotation(level.roll, level.pitch);
  return organizedFromMsg(msg, &rotation);
}

}  // namespace ouster_cluster

#endif  // OUSTER_CLUSTER__STEP_BLOCK_SCAN_HPP_
