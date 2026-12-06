#ifndef OUSTER_CLUSTER__STEP_BLOCK_OUTPUT_HPP_
#define OUSTER_CLUSTER__STEP_BLOCK_OUTPUT_HPP_

#include <geometry_msgs/msg/pose.hpp>
#include "ouster_cluster/imu_leveling.hpp"

namespace ouster_cluster
{
// Publication-only transform; the detector and filters retain leveled state.
class StepBlockOutput
{
public:
  // yaw [rad]: results are additionally turned about z into the frame they are published in
  // (the robot's body frame: the Ouster's lidar frame has +x towards its cable, 180 deg from the
  // robot's forward axis).
  StepBlockOutput(const ImuLevel & level, bool raw, double yaw = 0.0)
  : active_((raw && level.valid) || yaw != 0.0)
  {
    if (raw && level.valid) {
      // Same R_y(pitch) R_x(roll) order as levelCloud, retained in double precision.
      rotation_ = (Eigen::AngleAxisd(level.pitch, Eigen::Vector3d::UnitY()) *
        Eigen::AngleAxisd(level.roll, Eigen::Vector3d::UnitX())).toRotationMatrix().transpose();
    }
    if (yaw != 0.0) {
      rotation_ = (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix() * rotation_).eval();
    }
  }

  bool active() const {return active_;}

  template<class Point> void point(Point & p) const
  {
    if (!active_) {return;}
    const Eigen::Vector3d v = rotation_ * Eigen::Vector3d(p.x, p.y, p.z);
    p.x = v.x(); p.y = v.y(); p.z = v.z();
  }

  void pose(geometry_msgs::msg::Pose & p) const
  {
    if (!active_) {return;}
    point(p.position);
    const auto & o = p.orientation;
    const Eigen::Quaterniond q = Eigen::Quaterniond(rotation_) * Eigen::Quaterniond(o.w, o.x, o.y, o.z);
    p.orientation.x = q.x(); p.orientation.y = q.y();
    p.orientation.z = q.z(); p.orientation.w = q.w();
  }

  void covariance(std::array<double, 36> & covariance) const
  {
    if (!active_) {return;}
    Eigen::Map<Eigen::Matrix<double, 6, 6, Eigen::RowMajor>> c(covariance.data());
    for (int row = 0; row < 6; row += 3) {for (int col = 0; col < 6; col += 3) {
      c.block<3, 3>(row, col) = (rotation_ * c.block<3, 3>(row, col) * rotation_.transpose()).eval();
    }}
  }

private:
  bool active_;
  Eigen::Matrix3d rotation_ = Eigen::Matrix3d::Identity();
};
}  // namespace ouster_cluster
#endif  // OUSTER_CLUSTER__STEP_BLOCK_OUTPUT_HPP_
