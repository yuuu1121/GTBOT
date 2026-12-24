#ifndef OUSTER_CLUSTER__IMU_LEVELING_HPP_
#define OUSTER_CLUSTER__IMU_LEVELING_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <limits>
#include <string>
#include <Eigen/Geometry>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace ouster_cluster
{
inline double imuStamp(const builtin_interfaces::msg::Time & t)
{return t.sec + t.nanosec * 1e-9;}

struct ImuLevel
{
  bool valid = false;
  double roll = 0, pitch = 0, imu_roll = 0, imu_pitch = 0, sensor_yaw = 0;
};

class ImuLevelFilter
{
public:
  explicit ImuLevelFilter(double tau = 0.5, double max_age = 0.5)
  : tau_(tau), max_age_(max_age) {}

  // Ouster metadata contains row-major homogeneous transforms, in either the
  // legacy top-level layout or the current *_intrinsics objects. Translation
  // does not change gravity; accelerations from lever-arm motion are unmodeled.
  bool metadata(const std::string & json)
  {
    Eigen::Matrix3d lidar, imu;
    if (!rotation(json, "lidar_to_sensor_transform", lidar) ||
      !rotation(json, "imu_to_sensor_transform", imu)) {return false;}
    const Eigen::Matrix3d next = lidar.transpose() * imu;
    if (!next.isApprox(imu_to_lidar_, 1e-9)) {history_.clear();}
    imu_to_lidar_ = next;
    return true;
  }

  void add(const sensor_msgs::msg::Imu & msg)
  {
    const double t = imuStamp(msg.header.stamp);
    if (!history_.empty() && t < history_.back().t - max_age_) {history_.clear();}
    if (!history_.empty() && t <= history_.back().t) {return;}
    const auto & a = msg.linear_acceleration;
    const auto & w = msg.angular_velocity;
    Eigen::Vector3d acc = imu_to_lidar_ * Eigen::Vector3d(a.x, a.y, a.z);
    const Eigen::Vector3d omega = imu_to_lidar_ * Eigen::Vector3d(w.x, w.y, w.z);
    if (!acc.allFinite() || !omega.allFinite()) {return;}
    const double acc_norm = acc.norm();
    const bool have_acc = acc_norm > 1e-6;
    if (have_acc) {acc.normalize();}
    if (history_.empty() || t - history_.back().t > max_age_) {
      if (!have_acc) {return;}
      gravity_ = acc; accel_ = acc;
      bias_.setZero(); bias_sum_.setZero(); bias_count_ = 0;
      bias_ready_ = false; quiet_start_ = t; sensor_yaw_ = 0;
    }
    const bool quiet = omega.norm() < M_PI / 180 && std::abs(acc_norm - 9.81) < .3;
    if (quiet) {
      if (bias_count_ == 0) {quiet_start_ = t;}
      bias_sum_ += omega; ++bias_count_;
      if (t - quiet_start_ >= 1) {
        if (!bias_ready_) {bias_ = bias_sum_ / bias_count_; bias_ready_ = true;}
        // Gravity cannot observe yaw-axis bias; update z only from quiet gyro samples.
        bias_.z() = bias_sum_.z() / bias_count_;
      }
    } else {bias_sum_.setZero(); bias_count_ = 0;}
    const bool settled_quiet = quiet && t - quiet_start_ >= 1;
    const Eigen::Vector3d corrected = omega - bias_;
    if (!history_.empty() && t - history_.back().t <= max_age_) {
      const double dt = t - history_.back().t;
      const Eigen::Vector3d turn = -0.5 * (last_omega_ + corrected) * dt;
      if (turn.norm() > 1e-12) {
        gravity_ = Eigen::AngleAxisd(turn.norm(), turn.normalized()) * gravity_;
      }
      if (have_acc) {
        // Upward gravity uses -omega cross gravity propagation, so the
        // bias feedback is predicted cross measured (opposite attitude error).
        if (bias_ready_ && settled_quiet) {
          bias_.head<2>() += .01 * gravity_.cross(acc).head<2>() * dt;
        }
        const double alpha = tau_ > 0 ? -std::expm1(-dt / tau_) : 1;
        gravity_ = ((1 - alpha) * gravity_ + alpha * acc).normalized();
        accel_ = ((1 - alpha) * accel_ + alpha * acc).normalized();
      }
    }
    const auto tilt = angles(gravity_);
    const double yaw_rate = (corrected.y() * std::sin(tilt.x()) + corrected.z() * std::cos(tilt.x())) /
      std::max(0.01, std::cos(tilt.y()));
    if (!history_.empty() && t - history_.back().t <= max_age_) {
      sensor_yaw_ += 0.5 * (last_yaw_rate_ + yaw_rate) * (t - history_.back().t);
    }
    last_yaw_rate_ = yaw_rate;
    last_omega_ = corrected;
    history_.push_back({t, tilt, angles(accel_), sensor_yaw_});
    // More than a full scan of history, bounded for a long-running node.
    while (history_.size() > 2 && history_.front().t < t - 10) {history_.pop_front();}
  }

  ImuLevel at(double t) const
  {
    ImuLevel out;
    if (history_.empty() || t < history_.front().t || t - history_.back().t > max_age_) {
      return out;
    }
    auto hi = std::lower_bound(history_.begin(), history_.end(), t,
      [](const Sample & s, double time) {return s.t < time;});
    Eigen::Vector2d tilt, acc;
    if (hi == history_.end()) {tilt = history_.back().tilt; acc = history_.back().acc; out.sensor_yaw = history_.back().yaw;}
    else if (hi == history_.begin()) {tilt = hi->tilt; acc = hi->acc; out.sensor_yaw = hi->yaw;}
    else {
      const auto & lo = *std::prev(hi);
      if (t - lo.t > max_age_ || hi->t - lo.t > max_age_) {return out;}
      const double f = (t - lo.t) / (hi->t - lo.t);
      tilt = lo.tilt + f * (hi->tilt - lo.tilt);
      acc = lo.acc + f * (hi->acc - lo.acc);
      out.sensor_yaw = lo.yaw + f * (hi->yaw - lo.yaw);
    }
    out.valid = true; out.roll = tilt.x(); out.pitch = tilt.y();
    out.imu_roll = acc.x(); out.imu_pitch = acc.y();
    return out;
  }

  // Target-relative yaw rate over a scan interval; used only for KF prediction.
  // No absolute gyro yaw is applied to the cloud or published pose frame.
  double targetYawRate(double from, double to) const
  {
    if (to - from < .02 || to - from > .5) {return std::numeric_limits<double>::quiet_NaN();}
    const auto a = at(from), b = at(to);
    if (!a.valid || !b.valid) {return std::numeric_limits<double>::quiet_NaN();}
    for (std::size_t i = 1; i < history_.size(); ++i) {
      if (history_[i].t > from && history_[i - 1].t < to &&
        history_[i].t - history_[i - 1].t > max_age_) {return std::numeric_limits<double>::quiet_NaN();}
    }
    return -(b.sensor_yaw - a.sensor_yaw) / (to - from);
  }

private:
  struct Sample {double t; Eigen::Vector2d tilt, acc; double yaw;};
  static Eigen::Vector2d angles(const Eigen::Vector3d & g)
  {return {std::atan2(g.y(), g.z()), std::atan2(-g.x(), std::hypot(g.y(), g.z()))};}
  static bool rotation(const std::string & json, const char * key, Eigen::Matrix3d & out)
  {
    const auto pos = json.find(std::string("\"") + key + "\"");
    if (pos == std::string::npos) {return false;}
    const auto start = json.find('[', pos), end = json.find(']', start);
    if (start == std::string::npos || end == std::string::npos) {return false;}
    const char * cur = json.c_str() + start + 1;
    std::array<double, 16> values{};
    for (auto & value : values) {
      while (*cur == ' ' || *cur == '\n' || *cur == '\r' || *cur == '\t' || *cur == ',') {++cur;}
      char * next = nullptr; value = std::strtod(cur, &next);
      if (next == cur || next > json.c_str() + end || !std::isfinite(value)) {return false;}
      cur = next;
    }
    for (int r = 0; r < 3; ++r) {for (int c = 0; c < 3; ++c) {out(r, c) = values[r * 4 + c];}}
    return (out.transpose() * out).isApprox(Eigen::Matrix3d::Identity(), 1e-6) &&
           std::abs(out.determinant() - 1) < 1e-6;
  }
  double tau_, max_age_, sensor_yaw_ = 0, last_yaw_rate_ = 0;
  Eigen::Matrix3d imu_to_lidar_ = Eigen::Vector3d(-1, -1, 1).asDiagonal();
  Eigen::Vector3d gravity_{0, 0, 1}, accel_{0, 0, 1}, last_omega_{0, 0, 0};
  Eigen::Vector3d bias_ = Eigen::Vector3d::Zero(), bias_sum_ = Eigen::Vector3d::Zero();
  double quiet_start_ = 0;
  int bias_count_ = 0;
  bool bias_ready_ = false;
  std::deque<Sample> history_;
};

inline Eigen::Matrix3f levelRotation(double roll, double pitch)
{
  // Sensor attitude is R_y(pitch) R_x(roll): this is the inverse of the
  // level-to-sensor tilt, mapping measured upward gravity onto +z (yaw=0).
  return (Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX())).toRotationMatrix().cast<float>();
}

// Rotates one point in place. False: not a return (NaN or all zero), left as it is.
inline bool levelPoint(const Eigen::Matrix3f & rotation, float & x, float & y, float & z)
{
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) ||
    (x == 0 && y == 0 && z == 0)) {return false;}
  const float nx = rotation(0, 0) * x + rotation(0, 1) * y + rotation(0, 2) * z;
  const float ny = rotation(1, 0) * x + rotation(1, 1) * y + rotation(1, 2) * z;
  const float nz = rotation(2, 0) * x + rotation(2, 1) * y + rotation(2, 2) * z;
  x = nx; y = ny; z = nz;
  return true;
}

inline sensor_msgs::msg::PointCloud2 levelCloud(
  sensor_msgs::msg::PointCloud2 out, double roll, double pitch)
{
  // Lvalues retain copy semantics; an owned scan can be moved to avoid a 12 MB copy.
  const auto & cloud = out;
  std::array<std::size_t, 3> offsets{};
  int found = 0;
  for (const auto & f : cloud.fields) {
    const int axis = f.name == "x" ? 0 : f.name == "y" ? 1 : f.name == "z" ? 2 : -1;
    if (axis >= 0) {
      if (f.datatype != sensor_msgs::msg::PointField::FLOAT32 ||
        f.offset + sizeof(float) > cloud.point_step) {return out;}
      offsets[axis] = f.offset; ++found;
    }
  }
  if (found != 3 || cloud.row_step < static_cast<std::size_t>(cloud.width) * cloud.point_step ||
    static_cast<std::size_t>(cloud.row_step) * cloud.height > cloud.data.size()) {return out;}
  const uint16_t probe = 1;
  const bool swap = cloud.is_bigendian != (*reinterpret_cast<const uint8_t *>(&probe) == 0);
  const Eigen::Matrix3f rotation = levelRotation(roll, pitch);
  if (!swap) {
    // Common native-endian path: explicit scalar loads avoid per-component
    // byte-array construction in the 262144-point scan loop.
    for (std::size_t r = 0; r < cloud.height; ++r) {
      auto * base = out.data.data() + r * cloud.row_step;
      for (std::size_t c = 0; c < cloud.width; ++c, base += cloud.point_step) {
        float x, y, z;
        std::memcpy(&x, base + offsets[0], 4);
        std::memcpy(&y, base + offsets[1], 4);
        std::memcpy(&z, base + offsets[2], 4);
        if (!levelPoint(rotation, x, y, z)) {continue;}
        std::memcpy(base + offsets[0], &x, 4);
        std::memcpy(base + offsets[1], &y, 4);
        std::memcpy(base + offsets[2], &z, 4);
      }
    }
    return out;
  }
  for (std::size_t r = 0; r < cloud.height; ++r) {for (std::size_t c = 0; c < cloud.width; ++c) {
    auto * base = out.data.data() + r * cloud.row_step + c * cloud.point_step;
    Eigen::Vector3f p;
    for (int k = 0; k < 3; ++k) {
      std::array<uint8_t, 4> bytes;
      std::memcpy(bytes.data(), base + offsets[k], 4);
      if (swap) {std::reverse(bytes.begin(), bytes.end());}
      std::memcpy(&p[k], bytes.data(), 4);
    }
    if (!p.allFinite() || p.squaredNorm() == 0) {continue;}
    p = rotation * p;
    for (int k = 0; k < 3; ++k) {
      std::array<uint8_t, 4> bytes;
      std::memcpy(bytes.data(), &p[k], 4);
      if (swap) {std::reverse(bytes.begin(), bytes.end());}
      std::memcpy(base + offsets[k], bytes.data(), 4);
    }
  }}
  return out;
}
}  // namespace ouster_cluster
#endif  // OUSTER_CLUSTER__IMU_LEVELING_HPP_
