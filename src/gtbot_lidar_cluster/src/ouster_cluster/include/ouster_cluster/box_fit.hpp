// BEV rectangle fitting + absolute-length gates for the 16(W)x8(H)x9(D) box.
// A rotating cuboid shows one or two vertical faces. Seen from above, the
// two-face (L-shaped) case is handled by fitting an oriented rectangle over
// the cluster's XY points (theta scan + closeness score — the search-based
// rectangle fit used for vehicle boxes). Gates are ABSOLUTE lengths only:
// hard caps first (a measured side can be SHORTER than the true edge from
// grazing incidence, never longer), then major ∈ 16±tol OR minor ∈ 9±tol.
// No ratio tests. A near-degenerate rectangle (minor side thinner than
// degenerate_b) means only one face is visible — the caller falls back to
// the proven BEV line-segment extractor (extractBevLineSegments + MAD-
// trimming refine) and classifies the segment by the same absolute gates.
#ifndef OUSTER_CLUSTER__BOX_FIT_HPP_
#define OUSTER_CLUSTER__BOX_FIT_HPP_

#include <algorithm>
#include <cmath>
#include <vector>

#include <Eigen/Dense>

#include "ouster_cluster/cluster_logic.hpp"  // ouster_cluster::Cloud

namespace ouster_cluster
{

struct BoxFitParams
{
  double angle_step_deg = 1.0;  // theta scan resolution (0..90 deg)
  double len_a = 0.16;          // long side: 16x8 face width (m)
  double tol_a = 0.03;
  double len_b = 0.09;          // short side: 9 cm depth = normal axis (m)
  double tol_b = 0.02;
  double height = 0.08;         // z extent of the box (m)
  double tol_h = 0.03;
  double degenerate_b = 0.04;   // fitted minor side below this = single face
};

/// Oriented bounding rectangle of a 2D point set.
struct RectFit
{
  double yaw_major = 0.0;  // direction of the LONGER side (rad)
  double len_major = 0.0;
  double len_minor = 0.0;
  Eigen::Vector2d center = Eigen::Vector2d::Zero();
};

/// Search-based rectangle fit: scan theta over [0, 90) deg; at each theta
/// project the points onto the (theta, theta+90) axes and score how tightly
/// they hug the bounding rectangle's edges. The score is the SUM OF SQUARED
/// nearest-edge distances (variance criterion) — smooth in theta, so
/// per-frame noise cannot flip the argmax the way a reciprocal-closeness
/// score does (that made the two-face fit direction shake frame to frame).
/// Extents/centre come from END-TRIMMED projections, not min/max: a couple
/// of straggler points must not stretch an edge (min/max extents were the
/// other source of the shake — bounding boxes have zero outlier robustness,
/// unlike the segment path's MAD trim). O(n_angles x n_points).
inline bool fitRectangle(const Cloud & cloud, double angle_step_deg, RectFit & out)
{
  const std::size_t n = cloud.size();
  if (n < 3 || angle_step_deg <= 0.0) {return false;}
  std::vector<double> xs(n), ys(n);
  for (std::size_t i = 0; i < n; ++i) {
    xs[i] = cloud.points[i].x;
    ys[i] = cloud.points[i].y;
  }

  double best_cost = 1e18, best_theta = 0.0;
  std::vector<double> c1(n), c2(n);
  for (double deg = 0.0; deg < 90.0; deg += angle_step_deg) {
    const double th = deg * M_PI / 180.0;
    const double c = std::cos(th), s = std::sin(th);
    double min1 = 1e18, max1 = -1e18, min2 = 1e18, max2 = -1e18;
    for (std::size_t i = 0; i < n; ++i) {
      c1[i] = c * xs[i] + s * ys[i];
      c2[i] = -s * xs[i] + c * ys[i];
      min1 = std::min(min1, c1[i]); max1 = std::max(max1, c1[i]);
      min2 = std::min(min2, c2[i]); max2 = std::max(max2, c2[i]);
    }
    double cost = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
      const double d1 = std::min(c1[i] - min1, max1 - c1[i]);
      const double d2 = std::min(c2[i] - min2, max2 - c2[i]);
      const double d = std::min(d1, d2);
      cost += d * d;
    }
    if (cost < best_cost) {best_cost = cost; best_theta = th;}
  }

  const double c = std::cos(best_theta), s = std::sin(best_theta);
  for (std::size_t i = 0; i < n; ++i) {
    c1[i] = c * xs[i] + s * ys[i];
    c2[i] = -s * xs[i] + c * ys[i];
  }
  // end-trim: drop the k outermost points per side (k scales with n, capped)
  // — enough to shed stragglers, too few to shorten a real face
  const std::size_t k = std::clamp<std::size_t>(n / 100, 1, 5);
  std::sort(c1.begin(), c1.end());
  std::sort(c2.begin(), c2.end());
  const double min1 = c1[k], max1 = c1[n - 1 - k];
  const double min2 = c2[k], max2 = c2[n - 1 - k];
  const double l1 = max1 - min1, l2 = max2 - min2;
  const double m1 = 0.5 * (min1 + max1), m2 = 0.5 * (min2 + max2);
  out.center = Eigen::Vector2d(c * m1 - s * m2, s * m1 + c * m2);
  if (l1 >= l2) {
    out.yaw_major = best_theta;
    out.len_major = l1; out.len_minor = l2;
  } else {
    out.yaw_major = best_theta + M_PI_2;
    out.len_major = l2; out.len_minor = l1;
  }
  return true;
}

/// Result of judging a cluster against the box model.
struct BoxFit
{
  bool valid = false;        // cluster accepted as the box; yaw_normal usable
  bool single_face = false;  // rectangle degenerate -> use the segment path
  bool matched_a = false;    // major side passed the 16 gate
  bool matched_b = false;    // minor side passed the 9 gate
  double yaw_normal = 0.0;   // 16x8-face normal AXIS direction (rad, sign-free)
  Eigen::Vector2d center = Eigen::Vector2d::Zero();
  double len_major = 0.0, len_minor = 0.0;
};

/// Judge a fitted rectangle + measured z extent against the box model.
/// Order: degeneracy (one visible face -> caller runs the segment path),
/// hard caps (nothing measures LONGER than the physical edge), height band,
/// then the OR gate: major ~ 16 OR minor ~ 9. The normal axis is the minor
/// (9 cm depth) axis either way.
inline BoxFit classifyBoxFit(
  const RectFit & r, double z_extent, const BoxFitParams & p)
{
  BoxFit f;
  f.center = r.center;
  f.len_major = r.len_major;
  f.len_minor = r.len_minor;
  if (r.len_minor < p.degenerate_b) {
    f.single_face = true;
    return f;
  }
  if (r.len_major > p.len_a + p.tol_a) {return f;}  // longer than the box: not it
  if (r.len_minor > p.len_b + p.tol_b) {return f;}
  if (std::fabs(z_extent - p.height) > p.tol_h) {return f;}
  f.matched_a = std::fabs(r.len_major - p.len_a) <= p.tol_a;
  f.matched_b = std::fabs(r.len_minor - p.len_b) <= p.tol_b;
  if (!f.matched_a && !f.matched_b) {return f;}
  f.valid = true;
  f.yaw_normal = r.yaw_major + M_PI_2;  // normal = minor (depth) axis
  return f;
}

/// Single-face path: classify a BEV line segment (from the existing
/// extractor) by its absolute length. A ~16 cm segment is the 16x8 face ->
/// normal is its perpendicular (returns 1); a ~9 cm segment is the 9x8 side
/// face -> normal is the segment's own direction (returns 2; both give the
/// 9 cm depth axis). Neither -> 0, not the box.
inline int classifySegmentLength(
  double length, double yaw_seg, const BoxFitParams & p, double & yaw_normal)
{
  if (std::fabs(length - p.len_a) <= p.tol_a) {
    yaw_normal = yaw_seg + M_PI_2;
    return 1;
  }
  if (std::fabs(length - p.len_b) <= p.tol_b) {
    yaw_normal = yaw_seg;
    return 2;
  }
  return 0;
}

/// Extent of the points in a band around the line through `origin` along
/// `yaw` — with the DIRECTION FIXED by the caller. Used for the 9 face once
/// the 16 face is confirmed: the box's orthogonality determines the 9
/// direction (16 yaw + 90 deg), and a freely refit 9 segment swallows
/// corner points of the 16 face and comes out tilted. Points NEARER the
/// exclusion line (the refined 16 face) than the measure line are assigned
/// to that face and skipped — nearest-line assignment splits the corner
/// cleanly, where a fixed exclusion band would also eat the corner-side
/// centimetres of the true 9 face. Endpoints are end-trimmed like
/// fitRectangle's extents. Returns false with fewer than min_points points.
inline bool measureAxisExtent(
  const Cloud & cloud, const Eigen::Vector2d & origin, double yaw,
  double band, const Eigen::Vector2d & excl_p, double excl_yaw,
  double excl_band, int min_points,
  double & length, Eigen::Vector2d & p0, Eigen::Vector2d & p1)
{
  const Eigen::Vector2d dir(std::cos(yaw), std::sin(yaw));
  const Eigen::Vector2d nrm(-dir.y(), dir.x());
  const Eigen::Vector2d edir(std::cos(excl_yaw), std::sin(excl_yaw));
  const Eigen::Vector2d enrm(-edir.y(), edir.x());
  std::vector<double> ts;
  ts.reserve(cloud.size());
  for (const auto & q : cloud.points) {
    const Eigen::Vector2d d(q.x - origin.x(), q.y - origin.y());
    const double w = std::fabs(nrm.dot(d));
    if (w > band) {continue;}
    if (excl_band > 0.0) {
      const Eigen::Vector2d de(q.x - excl_p.x(), q.y - excl_p.y());
      if (std::fabs(enrm.dot(de)) < w) {continue;}  // nearer the other face
    }
    ts.push_back(dir.dot(d));
  }
  if (static_cast<int>(ts.size()) < std::max(min_points, 2)) {return false;}
  std::sort(ts.begin(), ts.end());
  const std::size_t k = std::min<std::size_t>(
    std::max<std::size_t>(ts.size() / 50, 1), (ts.size() - 1) / 2);
  const double lo = ts[k], hi = ts[ts.size() - 1 - k];
  length = hi - lo;
  p0 = origin + lo * dir;
  p1 = origin + hi * dir;
  return true;
}

/// Robust z band of a cloud: [p05, p95] percentiles (a stray cannot stretch
/// the measured height the way min/max would).
inline void robustZBand(const Cloud & cloud, float & z_lo, float & z_hi)
{
  z_lo = z_hi = 0.f;
  if (cloud.empty()) {return;}
  std::vector<float> zs;
  zs.reserve(cloud.size());
  for (const auto & p : cloud.points) {zs.push_back(p.z);}
  const std::size_t lo = static_cast<std::size_t>(0.05 * (zs.size() - 1));
  const std::size_t hi = static_cast<std::size_t>(0.95 * (zs.size() - 1));
  std::nth_element(zs.begin(), zs.begin() + lo, zs.end());
  z_lo = zs[lo];
  std::nth_element(zs.begin(), zs.begin() + hi, zs.end());
  z_hi = zs[hi];
}

}  // namespace ouster_cluster

#endif  // OUSTER_CLUSTER__BOX_FIT_HPP_
