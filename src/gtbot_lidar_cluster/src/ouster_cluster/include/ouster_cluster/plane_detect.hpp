// ROS-independent geometric detection of an upright rectangular plate in a BEV
// (top-down) sense: preprocessing crop, a PCA test that a cluster is a thin,
// ~14cm-wide, ~10cm-tall plate, and the seed-grown recovery clustering.
#ifndef OUSTER_CLUSTER__PLANE_DETECT_HPP_
#define OUSTER_CLUSTER__PLANE_DETECT_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <unordered_map>
#include <vector>

#include <Eigen/Dense>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/PointIndices.h>
#include <pcl/filters/voxel_grid.h>

#include "ouster_cluster/cluster_logic.hpp"  // ouster_cluster::Cloud

namespace ouster_cluster
{

/// Parameters for the cheap front-of-pipeline cull that keeps the heavy stages
/// (RANSAC, clustering) fast enough to run in real time.
struct PreprocessParams
{
  double max_range = 3.0;    // drop points farther than this from the sensor (m); <=0 disables
  double z_min = -1.0;       // drop points below this height (m, sensor frame)
  double z_max = 1.0;        // drop points above this height (m, sensor frame)
  double voxel_leaf = 0.02;  // voxel edge for downsampling (m); <=0 disables
};

/// Range/height-crop then voxel-downsample `cloud`. Points farther than
/// `max_range` from the origin, or outside the [z_min, z_max] height band, are
/// dropped first (cheap, big cut), then a VoxelGrid collapses each
/// `voxel_leaf`-sized cell to one point. The z-band removes floor/ceiling so a
/// small cluster tolerance keeps objects separate. Range crop is skipped when
/// max_range <= 0; voxel when voxel_leaf <= 0. Returns a new cloud.
inline Cloud::Ptr preprocessCloud(const Cloud::Ptr & cloud, const PreprocessParams & p)
{
  auto out = Cloud::Ptr(new Cloud());
  if (!cloud || cloud->empty()) {
    if (cloud) {*out = *cloud;}
    return out;
  }

  // 1) range + height crop
  const bool do_range = p.max_range > 0.0;
  const double r2 = p.max_range * p.max_range;
  const Cloud::Ptr cropped = Cloud::Ptr(new Cloud());
  cropped->reserve(cloud->size());
  for (const auto & pt : cloud->points) {
    if (pt.z < p.z_min || pt.z > p.z_max) {continue;}
    if (do_range && pt.x * pt.x + pt.y * pt.y + pt.z * pt.z > r2) {continue;}
    cropped->push_back(pt);
  }
  cropped->width = cropped->size();
  cropped->height = 1;
  cropped->is_dense = true;

  // 2) voxel downsample
  if (p.voxel_leaf > 0.0 && !cropped->empty()) {
    pcl::VoxelGrid<pcl::PointXYZI> vg;
    vg.setInputCloud(cropped);
    const float leaf = static_cast<float>(p.voxel_leaf);
    vg.setLeafSize(leaf, leaf, leaf);
    vg.filter(*out);
  } else {
    *out = *cropped;
  }
  return out;
}

/// Tunable thresholds for the plate test.
struct PlateParams
{
  double thickness_max = 0.03;  // max spread along the thinnest axis (m)
  double width = 0.14;          // target BEV width (m)
  double height = 0.10;         // target height = z range (m)
  double size_tol = 0.03;       // +/- tolerance on width and height (m)
  double width_trim_pct = 0.0;  // 0 = off (max-min); else pct to 1-pct quantiles
                                // of XY major-axis projections, clamped to [0, 0.2]
  double headroom_ratio = 0.0;  // 0 = off; reject when count >= max(headroom_min_points, ratio * inliers)
  int headroom_min_points = 5;
  double headroom_band = 0.10;  // m, height of the checked band
  double headroom_gap = 0.03;  // m, minimum start above the fitted top
  double headroom_gap_per_m = 0.0183;  // 1.5 x OS0 ring spacing: skip missed top ring
  double headroom_margin_u = 0.02;  // m, footprint margin along the plate
  double headroom_half_v = 0.05;  // m, footprint half-depth across the plate
  double plane_trim_k = 0.0;    // 0 = off
  double plane_trim_floor = 0.005;  // m
  double height_ring_comp_range = 0.0;  // compensate beyond this range (m); 0 = off
  double height_ring_comp_per_m = 0.0122;  // OS0 ring spacing per metre
  double height_ring_comp_min_rings = 0.0;  // lift only when the cluster's RAW z
                                           // extent spans at least this many ring
                                           // spacings; 0 = always. FIT stage only: the
                                           // segment of a real 3-ring plate spans 2.0,
                                           // but recover's widened crop admits the 4th
                                           // ring so the cluster spans 3.0; a 2-ring
                                           // sliver stays at ~2.1 and must not be lifted.
  int min_points = 10;          // reject clusters with too few points
};

/// Result of testing a cluster against the plate model.
struct PlateFit
{
  bool is_plate = false;
  double bev_width = 0.0;                          // xy principal-axis length
  double height = 0.0;                             // z_max - z_min
  double thickness = 0.0;                          // spread along 3D min axis
  double yaw = 0.0;                                // xy principal-axis heading
  Eigen::Vector2d center_xy = Eigen::Vector2d::Zero();
  double z_min = 0.0;
  double z_max = 0.0;
};

/// Re-classify against the cluster's own plane using two robust residual trims.
/// Each pass considers the original indices so points may re-enter.
inline pcl::PointIndices plateInliers(
  const Cloud & cloud, const pcl::PointIndices & idx, const PlateParams & p)
{
  if (p.plane_trim_k <= 0.0 ||
    static_cast<int>(idx.indices.size()) < std::max(p.min_points, 3))
  {
    return idx;
  }
  const auto median = [](std::vector<double> values) {
      const auto mid = values.begin() + values.size() / 2;
      std::nth_element(values.begin(), mid, values.end());
      return values.size() % 2 ? *mid :
             0.5 * (*mid + *std::max_element(values.begin(), mid));
    };
  pcl::PointIndices current = idx;
  for (int pass = 0; pass < 2; ++pass) {
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    for (int i : current.indices) {
      const auto & pt = cloud.points[i];
      mean += Eigen::Vector3d(pt.x, pt.y, pt.z);
    }
    mean /= static_cast<double>(current.indices.size());
    Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
    for (int i : current.indices) {
      const auto & pt = cloud.points[i];
      const Eigen::Vector3d d = Eigen::Vector3d(pt.x, pt.y, pt.z) - mean;
      cov += d * d.transpose();
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(cov);
    const Eigen::Vector3d normal = es.eigenvectors().col(0);
    const auto residual = [&](int i) {
        const auto & pt = cloud.points[i];
        return (Eigen::Vector3d(pt.x, pt.y, pt.z) - mean).dot(normal);
      };
    std::vector<double> residuals;
    residuals.reserve(current.indices.size());
    for (int i : current.indices) {residuals.push_back(residual(i));}
    const double med = median(residuals);
    for (auto & r : residuals) {r = std::abs(r - med);}
    const double sigma = 1.4826 * median(residuals);
    const double lim = std::max(p.plane_trim_floor, p.plane_trim_k * sigma);
    pcl::PointIndices next = idx;
    next.indices.clear();
    for (int i : idx.indices) {
      if (std::abs(residual(i) - med) <= lim) {next.indices.push_back(i);}
    }
    if (static_cast<int>(next.indices.size()) < p.min_points) {return current;}
    current = std::move(next);
  }
  return current;
}

/// Count uncropped points above the fitted plate, beyond its own missed top ring.
inline int plateHeadroomCount(const Cloud & uncropped, const PlateFit & fit, const PlateParams & p)
{
  const double r = std::hypot(fit.center_xy.x(), fit.center_xy.y());
  const double gap = std::max(p.headroom_gap, p.headroom_gap_per_m * r);
  const double lo = fit.z_max + gap, hi = lo + p.headroom_band;
  const double half_u = 0.5 * fit.bev_width + p.headroom_margin_u;
  const double cs = std::cos(fit.yaw), sn = std::sin(fit.yaw);
  int count = 0;
  for (const auto & pt : uncropped.points) {
    if (!(pt.z > lo && pt.z <= hi)) {continue;}
    const double dx = pt.x - fit.center_xy.x(), dy = pt.y - fit.center_xy.y();
    const double u = cs * dx + sn * dy, v = -sn * dx + cs * dy;
    if (std::abs(u) <= half_u && std::abs(v) <= p.headroom_half_v) {++count;}
  }
  return count;
}

inline bool plateBlockedAbove(int count, std::size_t inliers, const PlateParams & p)
{
  if (p.headroom_ratio <= 0.0) {return false;}
  return count >= std::max(
    p.headroom_min_points, static_cast<int>(std::ceil(p.headroom_ratio * inliers)));
}

/// Test whether cluster `idx` of `cloud` is an upright ~width x ~height thin
/// plate. BEV width uses a 2D PCA on xy (z dropped) so the vertical extent does
/// not pollute the width; height is the z range; thickness is the smallest
/// spread of the full 3D PCA (planarity).
inline PlateFit fitRectangularPlate(
  const Cloud & cloud, const pcl::PointIndices & idx, const PlateParams & p)
{
  PlateFit f;
  const int n = static_cast<int>(idx.indices.size());
  if (n < p.min_points) {return f;}

  // ---- z range (height) + xy centroid ----
  double zmn = std::numeric_limits<double>::max();
  double zmx = std::numeric_limits<double>::lowest();
  Eigen::Vector2d mean_xy = Eigen::Vector2d::Zero();
  Eigen::Vector3d mean_3d = Eigen::Vector3d::Zero();
  for (int i : idx.indices) {
    const auto & pt = cloud.points[i];
    zmn = std::min<double>(zmn, pt.z);
    zmx = std::max<double>(zmx, pt.z);
    mean_xy += Eigen::Vector2d(pt.x, pt.y);
    mean_3d += Eigen::Vector3d(pt.x, pt.y, pt.z);
  }
  mean_xy /= n;
  mean_3d /= n;
  f.center_xy = mean_xy;
  f.z_min = zmn; f.z_max = zmx;
  f.height = zmx - zmn;

  // ---- thickness: smallest eigenvalue axis of 3D covariance ----
  Eigen::Matrix3d cov3 = Eigen::Matrix3d::Zero();
  for (int i : idx.indices) {
    Eigen::Vector3d d(cloud.points[i].x, cloud.points[i].y, cloud.points[i].z);
    d -= mean_3d;
    cov3 += d * d.transpose();
  }
  cov3 /= (n - 1);
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es3(cov3);
  const Eigen::Vector3d axis_min = es3.eigenvectors().col(0);  // smallest eigenvalue
  double tmn = std::numeric_limits<double>::max();
  double tmx = std::numeric_limits<double>::lowest();
  for (int i : idx.indices) {
    Eigen::Vector3d d(cloud.points[i].x, cloud.points[i].y, cloud.points[i].z);
    d -= mean_3d;
    const double t = d.dot(axis_min);
    tmn = std::min(tmn, t); tmx = std::max(tmx, t);
  }
  f.thickness = tmx - tmn;

  // ---- BEV width: 2D PCA on xy, length along the dominant xy axis ----
  Eigen::Matrix2d cov2 = Eigen::Matrix2d::Zero();
  for (int i : idx.indices) {
    Eigen::Vector2d d(cloud.points[i].x, cloud.points[i].y);
    d -= mean_xy;
    cov2 += d * d.transpose();
  }
  cov2 /= (n - 1);
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> es2(cov2);
  const Eigen::Vector2d axis_xy = es2.eigenvectors().col(1);  // largest
  f.yaw = std::atan2(axis_xy.y(), axis_xy.x());
  std::vector<double> widths;
  if (p.width_trim_pct > 0.0) {widths.reserve(n);}
  double wmn = std::numeric_limits<double>::max();
  double wmx = std::numeric_limits<double>::lowest();
  for (int i : idx.indices) {
    Eigen::Vector2d d(cloud.points[i].x, cloud.points[i].y);
    d -= mean_xy;
    const double w = d.dot(axis_xy);
    wmn = std::min(wmn, w); wmx = std::max(wmx, w);
    if (p.width_trim_pct > 0.0) {widths.push_back(w);}
  }
  if (p.width_trim_pct > 0.0) {
    const double pct = std::clamp(p.width_trim_pct, 0.0, 0.2);
    std::sort(widths.begin(), widths.end());
    f.bev_width = widths[std::llround((1.0 - pct) * (n - 1))] -
      widths[std::llround(pct * (n - 1))];
  } else {
    f.bev_width = wmx - wmn;
  }

  // ---- decision ----
  const bool thin = f.thickness <= p.thickness_max;
  const bool width_ok = std::abs(f.bev_width - p.width) <= p.size_tol;
  double height = f.height;  // keep the reported height as the raw z extent
  if (p.height_ring_comp_range > 0.0) {
    const double r = std::hypot(mean_xy.x(), mean_xy.y());
    if (r > p.height_ring_comp_range) {
      const double ring = p.height_ring_comp_per_m * r;
      if (p.height_ring_comp_min_rings <= 0.0 || height >= p.height_ring_comp_min_rings * ring) {
        height += ring;
      }
    }
  }
  const bool height_ok = std::abs(height - p.height) <= p.size_tol;
  f.is_plate = thin && width_ok && height_ok;
  return f;
}

/// Concatenate a set of clouds into one (no transform; sensor is static).
/// Used to accumulate the last N preprocessed frames so the plate's scan rings
/// interleave — at long range one frame's rings are too sparse to cluster, but
/// their union fills the gaps. Empty input -> empty cloud.
inline Cloud::Ptr accumulateClouds(const std::vector<Cloud::Ptr> & clouds)
{
  auto out = Cloud::Ptr(new Cloud());
  std::size_t total = 0;
  for (const auto & c : clouds) {if (c) {total += c->size();}}
  out->reserve(total);
  for (const auto & c : clouds) {
    if (!c) {continue;}
    for (const auto & pt : c->points) {out->push_back(pt);}
  }
  out->width = out->size();
  out->height = 1;
  out->is_dense = true;
  return out;
}

/// Exact euclidean clustering via a spatial hash instead of a KD-tree: the
/// same transitive "within `tol`" connectivity as PCL's
/// EuclideanClusterExtraction (cluster order unspecified; callers here pick by
/// centroid distance, not order). Points hash into cells of edge `tol`, so any
/// within-`tol` neighbour lies in the 27-cell cube around a point — checked
/// with a real distance test. No tree build, O(1) neighbour lookup: several
/// times faster than the KD-tree on the dense plate crops recovery feeds it.
/// Clusters smaller than `min_points` are dropped.
inline std::vector<pcl::PointIndices> clusterEuclideanGrid(
  const Cloud & cloud, double tol, int min_points)
{
  std::vector<pcl::PointIndices> out;
  const int n = static_cast<int>(cloud.size());
  if (n == 0 || tol <= 0.0) {return out;}

  const double inv = 1.0 / tol;
  // 21-bit packed cell key (same trick as bev_density's key3): collisions need
  // coordinates 2^21 cells apart — kilometres at plate-crop scale.
  const auto pack = [](std::int64_t cx, std::int64_t cy, std::int64_t cz) {
      return ((cx & 0x1fffffLL) << 42) | ((cy & 0x1fffffLL) << 21) | (cz & 0x1fffffLL);
    };
  const auto cellOf = [inv](float v) {
      return static_cast<std::int64_t>(std::floor(v * inv));
    };

  std::unordered_map<std::int64_t, std::vector<int>> grid;
  grid.reserve(static_cast<std::size_t>(n));
  for (int i = 0; i < n; ++i) {
    const auto & p = cloud.points[i];
    grid[pack(cellOf(p.x), cellOf(p.y), cellOf(p.z))].push_back(i);
  }

  const float tol2 = static_cast<float>(tol * tol);
  std::vector<char> used(n, 0);
  std::vector<int> stack;
  for (int i = 0; i < n; ++i) {
    if (used[i]) {continue;}
    used[i] = 1;
    stack.assign(1, i);
    pcl::PointIndices comp;
    while (!stack.empty()) {
      const int j = stack.back();
      stack.pop_back();
      comp.indices.push_back(j);
      const auto & pj = cloud.points[j];
      const std::int64_t cx = cellOf(pj.x), cy = cellOf(pj.y), cz = cellOf(pj.z);
      for (std::int64_t dx = -1; dx <= 1; ++dx) {
        for (std::int64_t dy = -1; dy <= 1; ++dy) {
          for (std::int64_t dz = -1; dz <= 1; ++dz) {
            const auto it = grid.find(pack(cx + dx, cy + dy, cz + dz));
            if (it == grid.end()) {continue;}
            for (const int k : it->second) {
              if (used[k]) {continue;}
              const auto & pk = cloud.points[k];
              const float ddx = pk.x - pj.x, ddy = pk.y - pj.y, ddz = pk.z - pj.z;
              if (ddx * ddx + ddy * ddy + ddz * ddz <= tol2) {
                used[k] = 1;
                stack.push_back(k);
              }
            }
          }
        }
      }
    }
    if (static_cast<int>(comp.indices.size()) >= min_points) {
      out.push_back(std::move(comp));
    }
  }
  return out;
}

/// Parameters for the seed-grown final plate clustering.
struct PlateRecoverParams
{
  double xy_half = 0.12;         // crop half-size around the seed centre (m):
                                 // plate physical half-width + margin, so a
                                 // shortened segment can still recover the
                                 // full plate from the raw points
  double z_margin_below = 0.0;   // crop below the seed z_min (m) — keep tight:
                                 // this is the floor guard
  double z_margin_above = 0.02;  // crop above the seed z_max (m)
  double height_ring_comp_range = 0.0;  // compensate beyond this range (m); 0 = off
  double height_ring_comp_per_m = 0.0122;  // OS0 ring spacing per metre
  double tolerance = 0.03;       // euclidean cluster tolerance (m)
  double tolerance_start_range = 1.2;  // start increasing beyond this seed range (m)
  double tolerance_per_m = 0.0;  // additional tolerance per metre; 0 = fixed
  double tolerance_max = 0.05;   // upper bound for range-adaptive tolerance (m)
  int min_points = 10;           // minimum crop/cluster size
  double maha_threshold = 7.815;  // squared Mahalanobis cutoff for the final
                                  // shape trim (chi^2 dof=3, 95%): strays that
                                  // rode into the cluster within tolerance but
                                  // sit off its shape are dropped; <= 0 disables
};

inline double plateRecoverTolerance(double r, const PlateRecoverParams & p)
{
  return p.tolerance_per_m > 0.0 ?
         std::min(std::max(p.tolerance, p.tolerance_max), p.tolerance + p.tolerance_per_m *
         std::max(0.0, r - p.tolerance_start_range)) : p.tolerance;
}

/// Final precision stage for a green (plate-classified) segment: crop `cloud`
/// around the seed (segment centre + its z-band), euclidean-cluster the crop,
/// and return the cluster nearest the seed as a new cloud. The node feeds the
/// DENSITY map here, not the raw preprocessed cloud: raw points let the stand
/// ride in and fuse with the plate, while the density map has already dropped
/// it (z-bin verticality gate). The price is that cells the density gate
/// dropped — the plate's sparse rim — cannot come back in this stage; see
/// growPlateCluster for the opt-in follow-up that restores them. The z-crop
/// keeps the floor out of the input so the cluster cannot bridge through it.
/// Returns an empty cloud when nothing qualifies.
inline Cloud::Ptr recoverPlateCluster(
  const Cloud::Ptr & cloud, double cx, double cy, double z_lo, double z_hi,
  const PlateRecoverParams & p)
{
  auto out = Cloud::Ptr(new Cloud());
  if (!cloud || cloud->empty()) {return out;}

  auto crop = Cloud::Ptr(new Cloud());
  crop->reserve(cloud->size());
  const double r = std::hypot(cx, cy);
  double zmin_crop = z_lo - p.z_margin_below;
  double zmax_crop = z_hi + p.z_margin_above;
  if (p.height_ring_comp_range > 0.0 && r > p.height_ring_comp_range) {
    const double comp = p.height_ring_comp_per_m * r;
    zmin_crop -= comp;
    zmax_crop += comp;
  }
  const float zmin = static_cast<float>(zmin_crop);
  const float zmax = static_cast<float>(zmax_crop);
  const float half = static_cast<float>(p.xy_half);
  for (const auto & pt : cloud->points) {
    if (std::fabs(pt.x - static_cast<float>(cx)) <= half &&
      std::fabs(pt.y - static_cast<float>(cy)) <= half &&
      pt.z >= zmin && pt.z <= zmax)
    {
      crop->push_back(pt);
    }
  }
  if (static_cast<int>(crop->size()) < p.min_points) {return out;}
  crop->width = crop->size();
  crop->height = 1;
  crop->is_dense = true;

  // exact euclidean clustering on a spatial hash — same connectivity as the
  // old KD-tree EuclideanClusterExtraction, several times faster on the dense
  // accumulated crop (no tree build, O(1) neighbour lookup)
  const auto clusters = clusterEuclideanGrid(
    *crop, plateRecoverTolerance(r, p), p.min_points);
  if (clusters.empty()) {return out;}

  // the seed sits at (cx, cy): take the cluster whose centroid is nearest —
  // NOT the biggest, which may be a denser neighbour inside the crop
  int best = -1;
  double best_d = std::numeric_limits<double>::max();
  for (std::size_t i = 0; i < clusters.size(); ++i) {
    double mx = 0.0, my = 0.0;
    for (int idx : clusters[i].indices) {
      mx += crop->points[idx].x;
      my += crop->points[idx].y;
    }
    const double n = static_cast<double>(clusters[i].indices.size());
    const double d = std::hypot(mx / n - cx, my / n - cy);
    if (d < best_d) {best_d = d; best = static_cast<int>(i);}
  }
  // final shape trim: points that chained into the cluster within tolerance
  // but lie off its estimated shape (mean + covariance) are dropped
  pcl::PointIndices keep = clusters[best];
  if (p.maha_threshold > 0.0) {
    keep = refineClusterMahalanobis(*crop, keep, p.maha_threshold);
  }
  out->reserve(keep.indices.size());
  for (int idx : keep.indices) {out->push_back(crop->points[idx]);}
  out->width = out->size();
  out->height = 1;
  out->is_dense = true;
  return out;
}

/// Opt-in second recover stage: grow a density-seeded `core` (the output of
/// recoverPlateCluster) with RAW preprocessed points. The density map drops
/// the plate's sparse rim cells, so the core comes back narrower than the
/// plate; the raw cloud still has those points. Feeding raw points straight
/// into the euclidean recover fused the stand onto the plate, so admission
/// here is by geometry instead: a raw point joins only if it lies within
/// `plane_dist_max` of the core's plane (centroid + smallest-variance axis;
/// the stand is not coplanar with the plate) AND within the range-adaptive recover tolerance of some
/// core point (connectivity, like the euclidean stage) AND inside the same
/// XY window / z-band as the recover crop. Single pass against the ORIGINAL
/// core only, so growth cannot chain outwards through admitted points. Raw
/// points that coincide with a core point are skipped (the density map keeps
/// the original coordinates, so they would be duplicates). Returns core +
/// admitted points as a new cloud.
inline Cloud::Ptr growPlateCluster(
  const Cloud::Ptr & raw, const Cloud::Ptr & core, double cx, double cy,
  double z_lo, double z_hi, double plane_dist_max, const PlateRecoverParams & p)
{
  auto out = Cloud::Ptr(new Cloud());
  if (core) {*out = *core;}
  if (!core || core->size() < 3 || !raw || raw->empty() || plane_dist_max <= 0.0) {
    return out;
  }

  // plane of the core: centroid + eigenvector of the smallest eigenvalue
  Eigen::Vector3d c = Eigen::Vector3d::Zero();
  for (const auto & q : core->points) {c += Eigen::Vector3d(q.x, q.y, q.z);}
  c /= static_cast<double>(core->size());
  Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
  for (const auto & q : core->points) {
    const Eigen::Vector3d d = Eigen::Vector3d(q.x, q.y, q.z) - c;
    cov += d * d.transpose();
  }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(cov);
  const Eigen::Vector3d n = es.eigenvectors().col(0);  // ascending eigenvalues

  const float zmin = static_cast<float>(z_lo - p.z_margin_below);
  const float zmax = static_cast<float>(z_hi + p.z_margin_above);
  const float half = static_cast<float>(p.xy_half);
  const double tolerance = plateRecoverTolerance(std::hypot(cx, cy), p);
  const float tol2 = static_cast<float>(tolerance * tolerance);
  for (const auto & pt : raw->points) {
    if (std::fabs(pt.x - static_cast<float>(cx)) > half ||
      std::fabs(pt.y - static_cast<float>(cy)) > half ||
      pt.z < zmin || pt.z > zmax)
    {
      continue;
    }
    const double dist = std::fabs((Eigen::Vector3d(pt.x, pt.y, pt.z) - c).dot(n));
    if (dist > plane_dist_max) {continue;}
    // ponytail: O(core x candidates) brute-force connectivity — the crop is a
    // few hundred points; hash it like clusterEuclideanGrid if accumulated
    // cores ever grow past a few thousand
    bool near = false, dup = false;
    for (const auto & q : core->points) {
      const float dx = pt.x - q.x, dy = pt.y - q.y, dz = pt.z - q.z;
      const float d2 = dx * dx + dy * dy + dz * dz;
      if (d2 < 1e-10f) {dup = true; break;}
      if (d2 <= tol2) {near = true;}
    }
    if (near && !dup) {out->push_back(pt);}
  }
  out->width = out->size();
  out->height = 1;
  out->is_dense = true;
  return out;
}

}  // namespace ouster_cluster

#endif  // OUSTER_CLUSTER__PLANE_DETECT_HPP_
