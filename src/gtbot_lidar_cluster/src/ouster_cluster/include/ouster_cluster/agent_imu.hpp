#pragma once

#include <algorithm>
#include <cmath>
#include <deque>
#include <vector>
#include <limits>

namespace ouster_cluster
{
// World yaw of the target robot ("agent") as its own IMU reports it, kept as a short history so
// the yaw it turned through between two lidar scans can be read back by time stamp.
//
// Only the change of yaw is used, never the absolute value: the agent's filter runs without a
// magnetometer, so its zero heading is arbitrary and drifts slowly, while the turn over 0.1 s is
// accurate. The stamps are the agent's clock; both machines must follow the same chrony server.
class AgentYawHistory
{
public:
  explicit AgentYawHistory(double max_gap_s = 0.1, double keep_s = 2.0)
  : max_gap_(max_gap_s), keep_(keep_s) {}

  // Orientation quaternion of sensor_msgs/Imu at time t [s]. Out-of-order samples are ignored.
  void add(double t, double qx, double qy, double qz, double qw)
  {
    const double norm = qx * qx + qy * qy + qz * qz + qw * qw;
    if (!std::isfinite(t) || !std::isfinite(norm) || norm < .5 || norm > 2) {return;}
    if (!samples_.empty() && t <= samples_.back().t) {return;}
    double yaw = std::atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz));
    if (!samples_.empty()) {      // unwrap: continue from the previous sample
      yaw = samples_.back().yaw + std::remainder(yaw - samples_.back().yaw, 2 * M_PI);
    }
    samples_.push_back({t, yaw});
    while (samples_.back().t - samples_.front().t > keep_) {samples_.pop_front();}
  }

  // Mean yaw rate [rad/s] over [from, to]. NaN when the history does not cover the interval:
  // nothing received yet, the link dropped samples for longer than max_gap, or the newest sample
  // is older than `to` by more than max_gap (then the interval ends at the newest sample).
  double rate(double from, double to) const
  {
    constexpr double nan = std::numeric_limits<double>::quiet_NaN();
    if (!(to - from >= .02) || to - from > .5 || samples_.size() < 2) {return nan;}
    if (samples_.front().t > from || samples_.back().t < to - max_gap_) {return nan;}
    const double end = std::min(to, samples_.back().t);
    if (end - from < .5 * (to - from)) {return nan;}
    for (std::size_t i = 1; i < samples_.size(); ++i) {
      if (samples_[i].t > from && samples_[i - 1].t < end &&
        samples_[i].t - samples_[i - 1].t > max_gap_) {return nan;}
    }
    return (at(end) - at(from)) / (end - from);
  }

  bool empty() const {return samples_.empty();}

private:
  struct Sample {double t, yaw;};
  double at(double t) const     // linear interpolation; t is inside the history
  {
    std::size_t hi = 1;
    while (hi + 1 < samples_.size() && samples_[hi].t < t) {++hi;}
    const auto & a = samples_[hi - 1], & b = samples_[hi];
    return a.yaw + (b.yaw - a.yaw) * (t - a.t) / (b.t - a.t);
  }
  double max_gap_, keep_;
  std::deque<Sample> samples_;
};

// Recent yaw measurements of one target, each carried forward to "now" by the rotation the gyros
// reported since it was taken. Their median is a reference that a minority of wrong measurements
// cannot move, and it does not lag a turning target because the gyros carry the turn.
//
// Why: the ICP can have a second minimum a few degrees from the right one and land in it on some
// frames (face-on at 0.8 m, 2026-12-02: -105 deg on 20 % of frames, truth -112 deg).
class YawOutlierWindow
{
public:
  // 30 frames (3 s): the wrong minimum comes in bursts (6-8 of 10 consecutive frames were seen),
  // so a 1 s window can be outvoted. Gyro bias over 3 s moves the median by well under a degree.
  explicit YawOutlierWindow(std::size_t frames = 30, std::size_t min_frames = 5)
  : frames_(frames), min_frames_(min_frames) {}

  void clear() {yaws_.clear(); have_reference_ = false; disagree_ = 0;}

  // Call once per scan before test()/add(): the target turned by `delta` [rad] since the last scan.
  void advance(double delta)
  {
    for (double & yaw : yaws_) {yaw += delta;}
    reference_ += delta;
  }

  // The filtered heading after this scan: the next measurement is judged against it (carried by
  // the gyros), not only against its recent peers. Peers alone fail when the wrong answer keeps
  // coming: 2026-12-02 16:58 the ICP sat a quarter turn off for seconds, outvoted the 3 s window
  // and the filter followed it through 130 deg while the gyros reported -0.6 deg/s.
  void setReference(double yaw) {reference_ = yaw; have_reference_ = true;}
  bool haveReference() const {return have_reference_;}
  double reference() const {return reference_;}

  enum Verdict {kUse = 0, kIgnore = 1, kRebase = 2};

  // Judge one measurement and add it to the window. kIgnore: do not use its yaw. kRebase: the
  // measurements have agreed with each other, and not with the reference, for rebase_frames in a
  // row; the reference is wrong (e.g. the track started a quarter turn off) and is dropped.
  Verdict check(double yaw, double limit, int rebase_frames)
  {
    const bool peers_disagree = outlier(yaw, limit);
    add(yaw);
    if (!have_reference_) {return peers_disagree ? kIgnore : kUse;}
    if (std::abs(std::remainder(yaw - reference_, 2 * M_PI)) <= limit) {disagree_ = 0; return kUse;}
    disagree_ = peers_disagree ? 0 : disagree_ + 1;
    if (disagree_ >= rebase_frames) {disagree_ = 0; have_reference_ = false; return kRebase;}
    return kIgnore;
  }

  // True when `yaw` is further than `limit` [rad] from the median of the window. False while the
  // window holds fewer than min_frames measurements.
  bool outlier(double yaw, double limit) const
  {
    if (yaws_.size() < min_frames_) {return false;}
    std::vector<double> diff;      // relative to the tested yaw, so wrapping at +-180 deg does not matter
    for (double other : yaws_) {diff.push_back(std::remainder(other - yaw, 2 * M_PI));}
    std::nth_element(diff.begin(), diff.begin() + diff.size() / 2, diff.end());
    return std::abs(diff[diff.size() / 2]) > limit;
  }

  void add(double yaw)
  {
    yaws_.push_back(yaw);
    while (yaws_.size() > frames_) {yaws_.pop_front();}
  }

  std::size_t size() const {return yaws_.size();}

private:
  std::size_t frames_, min_frames_;
  std::deque<double> yaws_;
  bool have_reference_ = false;
  double reference_ = 0;
  int disagree_ = 0;
};

// Which of the four look-alike facings (the block looks the same every quarter turn) an ICP yaw
// is reported in. The gyros (lidar + the target's own IMU) carry a reference heading from scan to
// scan; every ICP yaw is turned by whole quarter turns to the facing nearest that reference, and
// then corrects the reference a little. No measurement is ever dropped, so the filter keeps a yaw
// observation every scan (dropping them made it spin, 2026-12-02 17:28).
//
// Why: the lidar's wrong yaws are almost all whole quarter turns (8 snapshots 2026-12-02: within
// a facing the error is 1-4 deg; 2.4 m: 48 of 149 frames a quarter turn off), while the heading
// carried by the target's IMU stayed within 3.6 deg of the lidar's over 30 s.
class QuadrantAnchor
{
public:
  // init_frames: the reference starts from the facing most of the first scans agree on (one
  // scan is not enough: 1.7 m snapshot 2026-12-02 16:23 began with a yaw a quarter turn off).
  // window/majority: later the lidar's own facing replaces the reference only when more than
  // `majority` of the last `window` yaws agree on one other facing. It must outlast the lidar's
  // wrong spells: 2.4 m snapshot 18:45 had 45 of 49 consecutive yaws a quarter turn off.
  explicit QuadrantAnchor(std::size_t init_frames = 8, std::size_t window = 80, double majority = 0.75,
    double gain = 0.1)
  : init_frames_(init_frames), window_(window), majority_(majority), gain_(gain) {}

  void clear() {have_ = false; votes_.clear(); pending_.clear();}
  bool active() const {return have_;}
  double reference() const {return reference_;}

  // A yaw whose facing is known (the matte strip was seen) replaces the reference at once.
  // Returns whether the reported facing changed.
  bool set(double yaw)
  {
    const bool changed = !have_ || std::abs(std::remainder(yaw - reference_, 2 * M_PI)) > M_PI_4;
    have_ = true; reference_ = yaw; votes_.clear(); pending_.clear();
    return changed;
  }

  // Once per scan: the target turned by `delta` [rad] (as seen by the lidar) since the last scan.
  void advance(double delta)
  {
    if (!std::isfinite(delta)) {return;}
    reference_ += delta;
    for (double & yaw : pending_) {yaw += delta;}
  }

  // The ICP yaw of this scan, in the facing the reference supports. *turns: quarter turns removed
  // from the raw yaw. *rebased: the reported facing just changed (reference started, or the
  // lidar's facing replaced it) - a filter fed with these yaws should restart.
  double apply(double yaw, int * turns = nullptr, bool * rebased = nullptr)
  {
    if (rebased) {*rebased = false;}
    if (turns) {*turns = 0;}
    if (!have_) {
      pending_.push_back(yaw);
      if (pending_.size() < init_frames_) {return yaw;}
      // The facing with the most supporters (within 20 deg of each other) starts the reference.
      std::size_t best = 0, best_count = 0;
      for (std::size_t i = 0; i < pending_.size(); ++i) {
        std::size_t count = 0;
        for (double other : pending_) {count += std::abs(std::remainder(other - pending_[i], 2 * M_PI)) < 20 * M_PI / 180;}
        if (count > best_count) {best_count = count; best = i;}
      }
      double sum = 0;
      for (double other : pending_) {
        const double d = std::remainder(other - pending_[best], 2 * M_PI);
        if (std::abs(d) < 20 * M_PI / 180) {sum += d;}
      }
      reference_ = pending_[best] + sum / best_count;
      if (rebased) {*rebased = best_count < pending_.size();}
      have_ = true; votes_.clear(); pending_.clear();
    }
    int quarter = static_cast<int>(std::round(std::remainder(yaw - reference_, 2 * M_PI) / M_PI_2));
    votes_.push_back(((quarter % 4) + 4) % 4);
    while (votes_.size() > window_) {votes_.pop_front();}
    if (votes_.size() == window_) {
      std::size_t count[4] = {0, 0, 0, 0};
      for (int vote : votes_) {++count[vote];}
      for (int facing = 1; facing < 4; ++facing) {
        if (count[facing] > majority_ * window_) {
          reference_ += facing * M_PI_2;
          votes_.clear();
          quarter = static_cast<int>(std::round(std::remainder(yaw - reference_, 2 * M_PI) / M_PI_2));
          if (rebased) {*rebased = true;}
          break;
        }
      }
    }
    if (turns) {*turns = quarter;}
    const double corrected = std::remainder(yaw - quarter * M_PI_2, 2 * M_PI);
    reference_ += gain_ * std::remainder(corrected - reference_, 2 * M_PI);
    return corrected;
  }

private:
  std::size_t init_frames_, window_;
  double majority_, gain_;
  bool have_ = false;
  double reference_ = 0;
  std::deque<int> votes_;
  std::vector<double> pending_;
};
}  // namespace ouster_cluster
