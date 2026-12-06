#pragma once

#include <array>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <Eigen/Core>
#include <Eigen/Cholesky>
#include "ouster_cluster/step_block_icp.hpp"

namespace ouster_cluster
{
inline double stepKfWrap(double angle)
{
  angle = std::remainder(angle, 2 * M_PI);
  return angle <= -M_PI ? angle + 2 * M_PI : angle;
}

struct StepBlockKfParams
{
  double accel_std = 1.0, alpha_std = 500.0;  // m/s², degrees/s²
  double imu_rate_bias_std = 0.5;  // residual-rate process noise with IMU, degrees/s²
  // Same, while the target's own gyro rate is also given (step(), agent_yaw_rate): what is left
  // in the residual is then only the two gyro biases, so it may change slowly. degrees/s²
  double agent_rate_bias_std = 0.5;
  // The filter lives in the lidar's frame. When the lidar itself turns, a target that stands still
  // sweeps around it: with this on, position and velocity are turned by the lidar's own rotation
  // (imu_yaw_rate) in the prediction, instead of leaving it to the constant-velocity model, which
  // lags and coasts off sideways between measurements.
  bool ego_rotation = false;
  double admission_alpha_std = 1000.0;  // hard-gate angular acceleration, degrees/s²
  double accel_std_min = 0.002, alpha_std_min = 0.1;
  double position_floor = 0.0009, yaw_floor_deg = 0.7;
  double gate_chi2 = 11.3;
  int reset_frames = 10;
  // Height smoothing time constant [s]; 0 passes the measured z through unchanged. The measured z
  // steps by about one ring gap (0.0122 * range) as the base edge moves between rings, so a
  // still target shows 10-15 mm single-frame jumps without it.
  double z_tau_s = 0.0;
  // Roll/pitch smoothing time constant [s]; 0 passes the ICP tilt through unchanged (it is not a
  // KF state either, so a still target shows its frame-to-frame ICP scatter, ~0.3-0.7 deg).
  double tilt_tau_s = 0.0;

  bool valid() const
  {
    return std::isfinite(accel_std) && std::isfinite(alpha_std) &&
      std::isfinite(imu_rate_bias_std) && imu_rate_bias_std >= alpha_std_min &&
      std::isfinite(agent_rate_bias_std) && agent_rate_bias_std >= alpha_std_min &&
      std::isfinite(admission_alpha_std) && admission_alpha_std >= alpha_std &&
      std::isfinite(position_floor) && position_floor >= 0 &&
      std::isfinite(yaw_floor_deg) && yaw_floor_deg >= 0 &&
      std::isfinite(accel_std_min) && std::isfinite(alpha_std_min) &&
      accel_std_min >= 0 && alpha_std_min >= 0 && accel_std >= accel_std_min &&
      alpha_std >= alpha_std_min && std::isfinite(gate_chi2) && gate_chi2 > 0 && reset_frames > 0 &&
      std::isfinite(z_tau_s) && z_tau_s >= 0 && std::isfinite(tilt_tau_s) && tilt_tau_s >= 0;
  }
};

struct StepBlockKfResult
{
  using Matrix6 = Eigen::Matrix<double, 6, 6>;
  bool valid = false, rejected = false, stationary = false;
  Eigen::Vector3d t = Eigen::Vector3d::Zero();
  double roll = 0, pitch = 0, yaw = 0, vx = 0, vy = 0, omega = 0;
  Matrix6 pose_cov = Matrix6::Zero(), twist_cov = Matrix6::Zero();
  int frames_since_update = 0;
  std::uint64_t rejects = 0;
  double motion_factor = 0, innovation_chi2 = 0, huber_weight = 1;
};

// One CV state: (px, py, yaw, vx, vy, omega). Angular velocity is not wrapped.
// omega is the part of the yaw rate that no gyro explains: imu_yaw_rate (the lidar turning, seen
// as the target turning the other way) and agent_yaw_rate (the target turning, from its own IMU)
// drive the prediction directly, and the reported omega adds the agent's rate back.
class StepBlockKf
{
public:
  void reset() {*this = StepBlockKf{};}

  StepBlockKfResult step(const StepBlockIcpResult & measurement, double dt,
    double z_variance, const StepBlockKfParams & params = {},
    double imu_yaw_rate = std::numeric_limits<double>::quiet_NaN(),
    double agent_yaw_rate = std::numeric_limits<double>::quiet_NaN(),
    const Eigen::Vector3d * ego = nullptr)
  {
    // ego: how the sensor frame itself moved since the previous step, (dx, dy, dyaw) in the axes it
    // had at the previous step (from odometry). With it the prediction keeps a target that stands
    // still in the world where it is, whatever the sensor does, and the velocity state is the
    // target's own velocity over ground (in the sensor's current axes), not the relative one.
    using Matrix6 = StepBlockKfResult::Matrix6;
    if (!std::isfinite(dt) || dt < .02 || dt > .5) {dt = .1;}
    StepBlockKfResult out;
    Eigen::Matrix3d r;
    constexpr std::array<int, 3> axes{0, 1, 4};
    for (int a = 0; a < 3; ++a) {for (int b = 0; b < 3; ++b) {
      r(a, b) = measurement.cov(axes[a], axes[b]);
    }}
    r = ((r + r.transpose()) * .5).eval();
    const double xy_floor = std::pow(std::max(.0003, params.position_floor), 2);
    r(0, 0) = std::max(r(0, 0), xy_floor); r(1, 1) = std::max(r(1, 1), xy_floor);
    r(2, 2) = std::max(r(2, 2), std::pow(std::max(.1, params.yaw_floor_deg) * M_PI / 180, 2));
    // Ambiguous poses remain useful for translation; inflate all three axes.
    // Skipping them would discard that information and prematurely reset tracks.
    if (measurement.ambiguous) {r *= 4;}
    const bool usable = measurement.valid && measurement.t.allFinite() &&
      std::isfinite(measurement.yaw) && std::isfinite(measurement.roll) &&
      std::isfinite(measurement.pitch) && measurement.cov.allFinite() &&
      r.allFinite() && r.ldlt().isPositive();
    if (!initialized_ && usable) {
      x_ << measurement.t.x(), measurement.t.y(), stepKfWrap(measurement.yaw), 0, 0, 0;
      p_.setZero(); p_.topLeftCorner<3, 3>() = r;
      p_(3, 3) = p_(4, 4) = 1; p_(5, 5) = std::pow(M_PI / 2, 2);
      fast_p_ = p_; admission_p_ = p_;
      imu_active_ = std::isfinite(imu_yaw_rate);
      last_imu_rate_ = imu_active_ ? imu_yaw_rate : 0;
      agent_active_ = std::isfinite(agent_yaw_rate);
      last_agent_rate_ = agent_active_ ? agent_yaw_rate : 0;
      initialized_ = true; age_ = 0; z_count_ = 0; tilt_seen_ = false;
      cache(measurement, z_variance, dt, params.z_tau_s, params.tilt_tau_s);
    } else if (initialized_) {
      const bool imu_active = std::isfinite(imu_yaw_rate);
      if (imu_active && !imu_active_) {x_(5) -= imu_yaw_rate;}
      if (!imu_active && imu_active_) {x_(5) += last_imu_rate_;}
      imu_active_ = imu_active;
      if (imu_active) {last_imu_rate_ = imu_yaw_rate;}
      // The agent's rate coming or going moves that rotation between the input and the state.
      const bool agent_active = std::isfinite(agent_yaw_rate);
      if (agent_active && !agent_active_) {x_(5) -= agent_yaw_rate;}
      if (!agent_active && agent_active_) {x_(5) += last_agent_rate_;}
      agent_active_ = agent_active;
      if (agent_active) {last_agent_rate_ = agent_yaw_rate;}
      Matrix6 f = Matrix6::Identity(); f.topRightCorner<3, 3>() = dt * Eigen::Matrix3d::Identity();
      Eigen::Matrix<double, 6, 3> g;
      g.topRows<3>() = .5 * dt * dt * Eigen::Matrix3d::Identity();
      g.bottomRows<3>() = dt * Eigen::Matrix3d::Identity();
      Eigen::Vector3d low(std::pow(params.accel_std_min, 2), std::pow(params.accel_std_min, 2),
        std::pow(params.alpha_std_min * M_PI / 180, 2));
      Eigen::Vector3d high(std::pow(params.accel_std, 2), std::pow(params.accel_std, 2),
        std::pow((!imu_active ? params.alpha_std :
        agent_active ? params.agent_rate_bias_std : params.imu_rate_bias_std) * M_PI / 180, 2));
      if (ego && ego->allFinite()) {
        const double c = std::cos((*ego)[2]), s = std::sin((*ego)[2]);
        Matrix6 turn = Matrix6::Identity();   // into the new axes: Rz(-dyaw)
        turn(0, 0) = c; turn(0, 1) = s; turn(1, 0) = -s; turn(1, 1) = c;
        turn(3, 3) = c; turn(3, 4) = s; turn(4, 3) = -s; turn(4, 4) = c;
        x_(0) -= (*ego)[0]; x_(1) -= (*ego)[1];
        x_ = turn * x_;
        p_ = (turn * p_ * turn.transpose()).eval();
        fast_p_ = (turn * fast_p_ * turn.transpose()).eval();
        admission_p_ = (turn * admission_p_ * turn.transpose()).eval();
      } else if (params.ego_rotation && imu_active) {
        // imu_yaw_rate is the lidar's rotation as seen on the target (opposite sign), so a still
        // target's position turns about the lidar by +imu_yaw_rate * dt.
        const double c = std::cos(dt * imu_yaw_rate), s = std::sin(dt * imu_yaw_rate);
        Matrix6 turn = Matrix6::Identity();
        turn(0, 0) = c; turn(0, 1) = -s; turn(1, 0) = s; turn(1, 1) = c;
        turn(3, 3) = c; turn(3, 4) = -s; turn(4, 3) = s; turn(4, 4) = c;
        x_ = turn * x_;
        p_ = (turn * p_ * turn.transpose()).eval();
        fast_p_ = (turn * fast_p_ * turn.transpose()).eval();
        admission_p_ = (turn * admission_p_ * turn.transpose()).eval();
      }
      const Matrix6 propagated = f * p_ * f.transpose();
      const Matrix6 q_min = g * low.asDiagonal() * g.transpose();
      const Matrix6 q_range = g * (high - low).asDiagonal() * g.transpose();
      const double previous_yaw = x_(2);
      x_ = f * x_;
      // Optional target-relative gyro rate changes only the state prediction;
      // the original CV prediction is retained exactly when IMU is unavailable.
      if (imu_active || agent_active) {
        x_(2) = previous_yaw + dt * ((imu_active ? imu_yaw_rate : 0) + (agent_active ? agent_yaw_rate : 0) + x_(5));
      }
      x_(2) = stepKfWrap(x_(2));
      // A parallel Riccati covariance (not a second state) retains uncertainty
      // appropriate to the allowed acceleration before an onset is observable.
      const Matrix6 fast_prior = f * fast_p_ * f.transpose() + q_min + q_range;
      Eigen::Vector3d admission = high;
      admission[2] = std::pow(params.admission_alpha_std * M_PI / 180, 2);
      const Matrix6 admission_prior = f * admission_p_ * f.transpose() + g * admission.asDiagonal() * g.transpose();
      p_ = propagated + q_min;
      ++age_;
      if (usable) {
        const Eigen::Vector3d innovation(measurement.t.x() - x_(0), measurement.t.y() - x_(1),
          stepKfWrap(measurement.yaw - x_(2)));
        const Eigen::Matrix3d quiet_s = p_.topLeftCorner<3, 3>() + r;
        const Eigen::Vector3d standardized = innovation.cwiseQuotient(quiet_s.diagonal().cwiseSqrt());
        double coherent = 0;
        for (int i = 0; i < 3; ++i) {
          if (standardized[i] * previous_innovation_[i] > 0) {
            // Two barely significant residuals should not select full Q_max.
            const double evidence = std::min(std::abs(standardized[i]), std::abs(previous_innovation_[i]));
            const double evidence_factor = std::clamp((evidence - (i == 2 ? 2.5 : 1.5)) / 1.5, 0.0, 1.0);
            coherent = std::max(coherent, evidence_factor);
          }
        }
        previous_innovation_ = standardized;
        // Isolated impulses cannot open process noise. A coherent onset does,
        // then the mode decays as innovations become consistent with CV motion.
        // Square marginal evidence so ordinary correlated jitter opens Q gently.
        motion_ = std::max(coherent * coherent, motion_ * .25);
        p_ = ((1 - motion_) * p_ + motion_ * fast_prior).eval();
        const Eigen::Matrix3d gate_s = admission_prior.topLeftCorner<3, 3>() + r;
        out.innovation_chi2 = innovation.dot(gate_s.ldlt().solve(innovation));
        const double distance = std::sqrt(std::max(0.0, innovation.dot(quiet_s.ldlt().solve(innovation))));
        out.huber_weight = distance > 2.5 ? 2.5 / distance : 1;
        r /= out.huber_weight;
        const Eigen::Matrix3d s = p_.topLeftCorner<3, 3>() + r;
        if (out.innovation_chi2 > params.gate_chi2) {
          ++rejects_; out.rejected = true;
        } else {
          const Eigen::Matrix<double, 6, 3> k = s.ldlt().solve(p_.leftCols<3>().transpose()).transpose();
          x_ += k * innovation; x_(2) = stepKfWrap(x_(2));
          Matrix6 a = Matrix6::Identity(); a.leftCols<3>() -= k;
          p_ = (a * p_ * a.transpose() + k * r * k.transpose()).eval(); // Joseph form
          p_ = ((p_ + p_.transpose()) * .5).eval();
          age_ = 0; cache(measurement, z_variance, dt, params.z_tau_s, params.tilt_tau_s);
        }
      }
      if (usable && !out.rejected) {
        const Eigen::Matrix3d fast_s = fast_prior.topLeftCorner<3, 3>() + r;
        const Eigen::Matrix<double, 6, 3> fast_k =
          fast_s.ldlt().solve(fast_prior.leftCols<3>().transpose()).transpose();
        Matrix6 fast_a = Matrix6::Identity(); fast_a.leftCols<3>() -= fast_k;
        fast_p_ = fast_a * fast_prior * fast_a.transpose() + fast_k * r * fast_k.transpose();
        const Eigen::Matrix3d admission_s = admission_prior.topLeftCorner<3, 3>() + r;
        const Eigen::Matrix<double, 6, 3> admission_k =
          admission_s.ldlt().solve(admission_prior.leftCols<3>().transpose()).transpose();
        Matrix6 admission_a = Matrix6::Identity(); admission_a.leftCols<3>() -= admission_k;
        admission_p_ = admission_a * admission_prior * admission_a.transpose() + admission_k * r * admission_k.transpose();
      } else {fast_p_ = fast_prior; admission_p_ = admission_prior;}
      if (!usable) {
        p_ += motion_ * q_range;
        previous_innovation_.setZero();
      }
      if (age_ >= params.reset_frames) {
        const auto rejects = rejects_; const int age = age_;
        reset(); rejects_ = rejects; age_ = age;
      }
    }
    out.valid = initialized_; out.frames_since_update = age_; out.rejects = rejects_;
    out.motion_factor = motion_;
    if (!out.valid) {return out;}
    out.omega = x_(5) + (agent_active_ ? last_agent_rate_ : 0);
    if (age_ == 0 && x_.segment<2>(3).norm() < .05 && std::abs(out.omega) < 3 * M_PI / 180) {
      stationary_frames_ = std::min(10, stationary_frames_ + 1);
    } else {stationary_frames_ = 0;}
    out.stationary = stationary_frames_ >= 10;
    out.t << x_(0), x_(1), z_; out.yaw = x_(2); out.roll = roll_; out.pitch = pitch_;
    out.vx = x_(3); out.vy = x_(4);
    constexpr std::array<int, 3> ros_axes{0, 1, 5};
    for (int a = 0; a < 3; ++a) {for (int b = 0; b < 3; ++b) {
      out.pose_cov(ros_axes[a], ros_axes[b]) = p_(a, b);
      out.twist_cov(ros_axes[a], ros_axes[b]) = p_(a + 3, b + 3);
    }}
    out.pose_cov(2, 2) = z_variance_;
    out.pose_cov.block<2, 2>(3, 3) = tilt_cov_;
    out.twist_cov(2, 2) = out.twist_cov(3, 3) = out.twist_cov(4, 4) = 1e6;
    return out;
  }

private:
  void cache(const StepBlockIcpResult & m, double z_variance, double dt, double z_tau_s, double tilt_tau_s)
  {
    if (tilt_tau_s <= 0 || !tilt_seen_) {
      roll_ = m.roll; pitch_ = m.pitch;
    } else {
      const double gain = 1 - std::exp(-dt / tilt_tau_s);
      roll_ += gain * (m.roll - roll_); pitch_ += gain * (m.pitch - pitch_);
    }
    tilt_seen_ = true;
    if (z_tau_s <= 0) {
      z_ = m.t.z(); z_count_ = 0;
    } else {
      // Median of the last three measurements removes a single-frame ring step outright; the
      // first-order low-pass then follows real heave with time constant z_tau_s.
      z_recent_[z_count_ % 3] = m.t.z(); ++z_count_;
      if (z_count_ == 1) {
        z_ = m.t.z();
      } else {
        double median = m.t.z();
        if (z_count_ >= 3) {
          const double a = z_recent_[0], b = z_recent_[1], c = z_recent_[2];
          median = std::max(std::min(a, b), std::min(std::max(a, b), c));
        }
        z_ += (1 - std::exp(-dt / z_tau_s)) * (median - z_);
      }
    }
    z_variance_ = std::max(0.0, z_variance); tilt_cov_ = m.cov.block<2, 2>(2, 2);
  }
  bool initialized_ = false, imu_active_ = false, agent_active_ = false;
  double last_imu_rate_ = 0, last_agent_rate_ = 0;
  Eigen::Matrix<double, 6, 1> x_ = Eigen::Matrix<double, 6, 1>::Zero();
  StepBlockKfResult::Matrix6 p_ = StepBlockKfResult::Matrix6::Zero();
  Eigen::Matrix2d tilt_cov_ = Eigen::Matrix2d::Zero();
  double z_ = 0, roll_ = 0, pitch_ = 0, z_variance_ = 0, motion_ = 0;
  StepBlockKfResult::Matrix6 fast_p_ = StepBlockKfResult::Matrix6::Zero();
  StepBlockKfResult::Matrix6 admission_p_ = StepBlockKfResult::Matrix6::Zero();
  Eigen::Vector3d previous_innovation_ = Eigen::Vector3d::Zero();
  int age_ = 0, stationary_frames_ = 0;
  std::array<double, 3> z_recent_{};
  std::uint64_t z_count_ = 0;
  bool tilt_seen_ = false;
  std::uint64_t rejects_ = 0;
};
}  // namespace ouster_cluster
