// Reflective-tape anchor extraction. The target box stands on a floor
// cylinder wrapped in retroreflective tape, so tape returns saturate the
// reflectivity scale — a fixed threshold on the intensity slot (which carries
// reflectivity via scalar_field) isolates them. Tape returns are noisy in
// range (blooming), so they serve as a COARSE position reference only; the
// precise fit runs on the box points cropped relative to this anchor later.
#ifndef OUSTER_CLUSTER__ANCHOR_DETECT_HPP_
#define OUSTER_CLUSTER__ANCHOR_DETECT_HPP_

#include <algorithm>
#include <memory>
#include <vector>

#include "ouster_cluster/cluster_logic.hpp"  // ouster_cluster::Cloud
#include "ouster_cluster/plane_detect.hpp"   // clusterEuclideanGrid

namespace ouster_cluster
{

/// Points whose intensity slot (reflectivity, per scalar_field) is
/// >= refl_min. Returns a new cloud; empty input -> empty output.
inline Cloud::Ptr filterAnchorPoints(const Cloud::Ptr & cloud, double refl_min)
{
  auto out = Cloud::Ptr(new Cloud());
  if (!cloud || cloud->empty()) {return out;}
  out->reserve(cloud->size());
  const float t = static_cast<float>(refl_min);
  for (const auto & p : cloud->points) {
    if (p.intensity >= t) {out->push_back(p);}
  }
  out->width = out->size();
  out->height = 1;
  out->is_dense = cloud->is_dense;
  return out;
}

/// Split the thresholded points into candidate tape bands: euclidean-cluster
/// (spatial hash, tolerance `tol`) and return EVERY cluster holding
/// >= min_points, each as its own cloud. Sparse glints (few scattered
/// points) fall below min_points and vanish. No cluster is preferred here —
/// each candidate gets its own anchor + crop downstream, and the TARGET
/// gates (box dimensions / face fit) decide which candidate is the real
/// one. A per-cluster anchor also means blobs can never pollute each
/// other's median. tol/min_points <= 0 disables clustering (whole input
/// returned as the single candidate).
inline std::vector<Cloud::Ptr> anchorClusters(
  const Cloud::Ptr & cloud, double tol, int min_points)
{
  std::vector<Cloud::Ptr> out;
  if (!cloud || cloud->empty()) {return out;}
  if (tol <= 0.0 || min_points <= 0) {
    out.push_back(cloud);
    return out;
  }
  const auto clusters = clusterEuclideanGrid(*cloud, tol, min_points);
  out.reserve(clusters.size());
  for (const auto & c : clusters) {
    auto band = Cloud::Ptr(new Cloud());
    band->reserve(c.indices.size());
    for (int i : c.indices) {band->push_back(cloud->points[i]);}
    band->width = band->size();
    band->height = 1;
    band->is_dense = cloud->is_dense;
    out.push_back(band);
  }
  return out;
}

/// Coarse tape reference: median x/y and a high-percentile z (~tape top —
/// the box bottom sits just above it).
struct Anchor
{
  float x = 0.f, y = 0.f, z = 0.f;
};

/// Compute the anchor from the (denoised) tape points. Median x/y so bloomed
/// range outliers cannot drag the reference; z at `z_percentile` (0.9 ≈ tape
/// top) rather than max, again to shrug off strays. Returns false when fewer
/// than min_points points — no detection this frame.
inline bool computeAnchor(
  const Cloud::Ptr & tape, int min_points, double z_percentile, Anchor & out)
{
  if (!tape || static_cast<int>(tape->size()) < std::max(min_points, 1)) {return false;}
  std::vector<float> xs, ys, zs;
  xs.reserve(tape->size()); ys.reserve(tape->size()); zs.reserve(tape->size());
  for (const auto & p : tape->points) {
    xs.push_back(p.x); ys.push_back(p.y); zs.push_back(p.z);
  }
  const std::size_t mid = xs.size() / 2;
  std::nth_element(xs.begin(), xs.begin() + mid, xs.end());
  std::nth_element(ys.begin(), ys.begin() + mid, ys.end());
  const double pct = std::clamp(z_percentile, 0.0, 1.0);
  const std::size_t zi = static_cast<std::size_t>(pct * (zs.size() - 1));
  std::nth_element(zs.begin(), zs.begin() + zi, zs.end());
  out.x = xs[mid];
  out.y = ys[mid];
  out.z = zs[zi];
  return true;
}

/// Box-candidate crop relative to the anchor. A point survives when ALL hold:
///  - inside the XY window (± xy_half around the anchor)
///  - in the z band [anchor.z + z_lo, anchor.z + z_hi] (above the tape only —
///    cylinder/floor sit below and drop out; the upper bound keeps structures
///    above the box out)
///  - horizontal range >= the anchor's range + behind_margin: the tape
///    cylinder always sits NEARER the sensor than the box, so anything in
///    front of the tape cannot be the box
///  - below the reflectivity threshold (the noisy tape returns themselves
///    are excluded)
struct BoxCropParams
{
  double xy_half = 0.3;        // XY window half-size around the anchor (m)
  double z_lo = 0.02;          // ABOVE-anchor start: the cylinder's flat top
                               // ring sits at the box-bottom height, and a
                               // below-margin pulls it in — it welds onto the
                               // box in recover, inflating a/b past the caps
                               // and bridging into the cylinder (confirmed
                               // live 2026-07-22). Keep the bottom tight,
                               // like the plate recover's floor guard.
  double z_hi = 0.2;           // box height 0.08 + top margin
  double behind_margin = 0.0;  // point range must exceed anchor range by this
                               // (m); large negative effectively disables
  double refl_exclude = 100.0; // points at/above this are tape -> excluded
};

inline Cloud::Ptr cropBoxCandidates(
  const Cloud::Ptr & cloud, const Anchor & a, const BoxCropParams & p)
{
  auto out = Cloud::Ptr(new Cloud());
  if (!cloud || cloud->empty()) {return out;}
  out->reserve(cloud->size());
  const float half = static_cast<float>(p.xy_half);
  const float zmin = a.z + static_cast<float>(p.z_lo);
  const float zmax = a.z + static_cast<float>(p.z_hi);
  const float refl = static_cast<float>(p.refl_exclude);
  const float r_min = std::hypot(a.x, a.y) + static_cast<float>(p.behind_margin);
  for (const auto & q : cloud->points) {
    if (q.intensity >= refl) {continue;}
    if (std::fabs(q.x - a.x) > half || std::fabs(q.y - a.y) > half) {continue;}
    if (q.z < zmin || q.z > zmax) {continue;}
    if (std::hypot(q.x, q.y) < r_min) {continue;}  // in front of the tape
    out->push_back(q);
  }
  out->width = out->size();
  out->height = 1;
  out->is_dense = cloud->is_dense;
  return out;
}

}  // namespace ouster_cluster

#endif  // OUSTER_CLUSTER__ANCHOR_DETECT_HPP_
