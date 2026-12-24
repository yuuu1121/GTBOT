// ROS-independent port of step_block_fit.py: shared-yaw square fitting.
#ifndef OUSTER_CLUSTER__STEP_BLOCK_DETECT_HPP_
#define OUSTER_CLUSTER__STEP_BLOCK_DETECT_HPP_

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <numeric>
#include <string>
#include <map>
#include <set>
#include <vector>

#include "ouster_cluster/anchor_detect.hpp"

namespace ouster_cluster
{

struct OrganizedCloud
{
  int width = 0, height = 0;
  std::vector<float> x, y, z, refl, range;
  std::vector<uint8_t> valid;
};

struct StepBlockParams
{
  PreprocessParams preprocess{4.0, -1.5, 0.5, 0.0};
  double anchor_refl_min = 150.0, anchor_cluster_tol = 0.08;
  int anchor_min_points = 3;
  double anchor_z_percentile = 0.95;
  double roi_half = 0.15, roi_range_behind = 0.06, roi_range_depth = 0.20;
  double roi_z_cap = 0.25;
  double edge_tau = 0.05;
  int edge_mode = 2;
  double prior_gate_xy = 0.30;
  int prior_max_age = 5;
  int zbase_lock_frames = 10, zbase_lock_max_age = 30;
  double warm_rms_ok = 0.012;
  double low_h = 0.10, up_h = 0.08, low_side = 0.115, up_side = 0.060;
  double trim = 0.01, fit_cap = 0.02;
  double label_min_margin_deg = 10.0, max_fit_rms = 0.012;
  double gate_low_width_min = 0.10, gate_low_width_max = 0.175;
  double gate_width_ratio_min = 0.35, gate_width_ratio_max = 0.75;
  // Minimum tape points x range^2 [m^2] (the count falls with 1/range^2, so this is one number for
  // all ranges). 0: off. 2026-12-02, 0.9-2.1 m: the block 139-404, a small reflective object that
  // passed every geometry gate 2-10.
  double gate_tape_r2_min = 0.0;
  double pin_inside = 0.012;
  // Refine the base height from lidar rings lying on the horizontal step tops (and remember it in
  // the height lock). Assumes the tops are level: off for a floating block. 2026-12-02 on water,
  // 5020 frames: pinned height 11 mm above the coarse one, frames accepted 38 % with an own pin,
  // 78 % with a locked one, 97 % with neither.
  bool zbase_pin_enable = true;
  // Split lower/upper band between the top wide lidar ring and the first narrow ring above it
  // instead of at zbase + low_h (+- trim). The base height is only known to about one ring spacing
  // (21 mm at 1.7 m); when it came out ~8 mm high, the lowest ring of the upper block was counted
  // to the lower band and the frame failed the width ratio gate (floating block, 2026-12-02).
  // Not used while the height is pinned or locked.
  bool band_split_rings = false;
  // A lidar ring counts as "on the lower block" (wide) only if it is also wider than this fraction
  // of the widest rings; 0: the fixed 95 mm limit alone. Seen diagonally the upper block is 85 mm
  // wide (measured 80-86 mm raw, more after edge snapping) and the lower one 163 mm, so the fixed
  // limit put upper rings on the lower block and the base height came out 25 mm high (snapshot
  // 2026-12-02 17:04: tape top -172 mm, estimate -148 mm, frames accepted 16 %).
  double ring_narrow_ratio = 0.0;
  // Lower-band points further than this outside the fitted lower square are dropped (also from the
  // ICP input); 0: off. Up close the tape blooms: returns below the tape threshold spread up to
  // 18 cm sideways in the rows just above the tape (snapshot 2026-12-02 17:31, 0.52 m: 10-23 per
  // row, none on the upper block) and pulled the ICP 36 mm sideways whenever those rows were used.
  double lower_footprint_tol = 0.0;
  double upper_outline_tol = 0.0;   // > 0: drop returns over the lower box that lie outside its outline by more than this
  // Ring widths ignore points detached from the main group by more than this; 0: off.
  double ring_stray_gap = 0.0;
  // Upper-band points of a lidar ring that is wider than this (across the line of sight) are dropped;
  // 0: off. The upper step is at most up_side * sqrt(2) wide. A lidar that sits higher than the
  // lower block also sees that block's top face: a full-width layer of points right at the height
  // where the upper band starts, which otherwise counts as "upper" whenever the base height is
  // estimated a little low.
  double upper_ring_width_max = 0.0;
  // Accepted distance between the fitted centres of the upper and the lower square [m] (22.5 mm on the print).
  double gate_offset_min = 0.010, gate_offset_max = 0.045;
  // The reflective band around the base carries one matte strip at the back of the block (opposite
  // +x, about 40 mm wide). Points inside the band at or below this reflectivity count as the strip,
  // and a strip that is seen sets the facing instead of the upper/lower offset; 0: off. Seen from
  // behind, the upper block reads 15-20 mm too near and the offset all but vanishes (2026-12-03).
  // Measured at 1.0 m: band 148-177, strip 57-113 square-on and 30-112 at 40 deg.
  double tape_gap_refl_max = 0.0;
  // Which agent a block is, from the dark strips stuck on its reflective band (stepBlockTapePitch):
  // bright stretches nearer than this are agent 1's, further apart agent 2's, and one unbroken for
  // twice this is agent 1 with its strips blurred. 0: not judged.
  // Measured to 2.1 m; beyond tape_pitch_max_range agent 2's strips may blur too and nothing is judged.
  double tape_pitch_split = 0.0, tape_pitch_max_range = 3.5;   // range to the block centre
  // How far a row of the band must fall, and rise again, for that to be a strip: a share of the band beside
  // it. It goes with the tape the strips are made of (2026-12-22: 0.12-0.35 all read black insulating tape
  // right at 0.8 m and 1.5 m; the dark tape before it needed 0.04-0.05).
  double tape_strip_depth = 0.045;
  // Sideways half-size of the region for targets nearer than roi_near_range (0: roi_half at every
  // range). Close up the tape returns are pulled towards the lidar and the tape centroid, which
  // centres the region, is off the block; far away a wide region lets neighbouring objects in.
  double roi_half_near = 0.0, roi_near_range = 1.4;
  // How far the tape's top edge sits above the bottom of the lower block (the tape overlaps the
  // block). Measured on the real target 2026-12-02: 1-2 cm; step seen 75-80 mm above the tape top.
  double tape_overlap = 0.0;
  int min_above_pts = 10, min_low_pts = 8, min_up_pts = 3;
};

struct StepBlockTimings
{
  double crop_us = 0.0, edge_us = 0.0, seed_us = 0.0;
  double roi_us = 0.0, fit_us = 0.0, total_us = 0.0;
};

struct StepBlockResult
{
  bool valid = false, label_from_prior = false, warm_started = false;
  bool zbase_pinned = false, step_found = false, zbase_coarse = false;
  bool zbase_from_lock = false;
  bool label_from_gap = false;   // facing taken from the matte strip in the reflective band
  int gap_rows = 0;              // lidar rows in which that strip was seen
  int agent_id = 0;              // 1 or 2 by the strips on the reflective band, 0: not judged
  int tape_blocks = 0;           // most bright stretches of the band seen in one lidar row
  double tape_pitch = 0.0;       // [m] sideways spacing of those stretches, 0: no row showed two
  double low_width = 0.0, up_width = 0.0, width_ratio = 0.0;
  Eigen::Vector3d base_center = Eigen::Vector3d::Zero();
  Eigen::Vector2d cl = Eigen::Vector2d::Zero(), cu = Eigen::Vector2d::Zero();
  double yaw = 0.0, yaw_h = 0.0, margin_deg = 0.0, offset = 0.0;
  double rms = 0.0, zbase = 0.0;
  double zbase_span = 0.0;  // Intersection width; original tape bracket (gap) on fallback.
  double split_z = std::numeric_limits<double>::quiet_NaN();  // between top wide and first narrow ring
  int k = 0, candidate_index = -1, evaluated_candidates = 0;
  int track_index = -1;  // detectStepBlocks: index of the track this candidate was matched to, -1 = none
  std::size_t tape_count = 0, above_count = 0, lower_count = 0, upper_count = 0;
  std::size_t edge_count = 0, roi_count = 0;
  Cloud tape, lower, upper, edges;
  std::vector<int> roi_idx;
  std::vector<uint8_t> roi_band, roi_edge;
  std::string verdict = "no candidates";
  std::string candidate_verdicts;
  StepBlockTimings timings;
};

// NumPy percentile's default linear interpolation (anchor itself retains the
// existing computeAnchor order-statistic convention required by the spec).
inline double stepBlockPercentile(std::vector<double> values, double fraction)
{
  if (values.empty()) {return 0.0;}
  std::sort(values.begin(), values.end());
  const double index = fraction * (values.size() - 1);
  const auto lo = static_cast<std::size_t>(index);
  const auto hi = std::min(lo + 1, values.size() - 1);
  return values[lo] + (index - lo) * (values[hi] - values[lo]);
}

// Node-owned history, independent of the short-lived pose prior.
struct StepBlockZbaseLock
{
  struct Sample {Eigen::Vector2d xy; double z;};
  std::vector<Sample> samples;
  int age = 0;

  void advance(const StepBlockParams & p)
  {
    if (age < std::numeric_limits<int>::max()) {++age;}
    if (age > p.zbase_lock_max_age || p.zbase_lock_frames <= 0) {samples.clear();}
    while (samples.size() > static_cast<std::size_t>(std::max(0, p.zbase_lock_frames))) {
      samples.erase(samples.begin());
    }
  }

  bool value(const Eigen::Vector2d & xy, const StepBlockParams & p, double & z) const
  {
    std::vector<double> heights;
    for (const auto & sample : samples) {
      if ((sample.xy - xy).norm() <= p.prior_gate_xy) {heights.push_back(sample.z);}
    }
    if (heights.empty()) {return false;}
    z = stepBlockPercentile(heights, 0.5);
    return true;
  }

  void observe(const StepBlockResult & r, const StepBlockParams & p)
  {
    if (!r.valid || !r.zbase_pinned || p.zbase_lock_frames <= 0) {return;}
    samples.erase(std::remove_if(samples.begin(), samples.end(), [&](const Sample & sample) {
        return (sample.xy - r.cl).norm() > p.prior_gate_xy;
      }), samples.end());
    samples.push_back({r.cl, r.zbase});
    while (samples.size() > static_cast<std::size_t>(p.zbase_lock_frames)) {
      samples.erase(samples.begin());
    }
    age = 0;
  }
};

inline std::array<std::size_t, 2> stepBlockNeighbours(
  const OrganizedCloud & cloud, std::size_t i)
{
  const auto width = static_cast<std::size_t>(cloud.width);
  const auto col = i % width;
  const auto row = i - col;
  return {row + (col + width - 1) % width, row + (col + 1) % width};
}

inline uint8_t stepBlockEdge(const OrganizedCloud & cloud, std::size_t i, double tau)
{
  if (!cloud.valid[i]) {return 0;}
  for (const auto j : stepBlockNeighbours(cloud, i)) {
    if (!cloud.valid[j] || std::abs(cloud.range[i] - cloud.range[j]) > tau) {return 1;}
  }
  return 0;
}

inline std::vector<uint8_t> stepBlockEdges(const OrganizedCloud & cloud, double tau)
{
  std::vector<uint8_t> edges(cloud.valid.size(), 0);
  if (cloud.width <= 0) {return edges;}
  for (std::size_t i = 0; i < cloud.valid.size(); ++i) {edges[i] = stepBlockEdge(cloud, i, tau);}
  return edges;
}

inline pcl::PointXYZI stepBlockPoint(
  const OrganizedCloud & cloud, std::size_t i, const std::vector<uint8_t> & edges,
  const StepBlockParams & p)
{
  pcl::PointXYZI q;
  q.x = cloud.x[i]; q.y = cloud.y[i]; q.z = cloud.z[i]; q.intensity = cloud.refl[i];
  if (p.edge_mode == 2 && edges[i] && cloud.range[i] > 0.0f) {
    float near = cloud.range[i];
    for (const auto j : stepBlockNeighbours(cloud, i)) {
      if (cloud.valid[j]) {near = std::min(near, cloud.range[j]);}
    }
    if (cloud.range[i] - near > p.edge_tau) {
      const float scale = near / cloud.range[i];
      q.x *= scale; q.y *= scale; q.z *= scale;
    }
  }
  return q;
}

// Shared ring grouping for the interval estimator and horizontal-face pins.
struct StepBlockRing
{
  std::vector<std::size_t> indices;
  double z = 0.0, width = 0.0;
};

// Width of a ring ignoring detached points: the extent of the largest group of points whose
// neighbours are at most stray_gap apart (0: plain min..max). One stray return 9 cm beside the
// upper block made its row 158 mm "wide" (snapshot 2026-12-02 17:47, 1.7 m, 14 points in the row).
inline double stepBlockRingWidth(
  const std::vector<std::size_t> & indices, const std::vector<double> & v, double stray_gap)
{
  std::vector<double> s;
  for (const auto i : indices) {s.push_back(v[i]);}
  if (s.empty()) {return 0.0;}
  std::sort(s.begin(), s.end());
  if (stray_gap <= 0) {return s.back() - s.front();}
  double best = 0.0; std::size_t best_count = 0;
  for (std::size_t begin = 0; begin < s.size();) {
    std::size_t end = begin + 1;
    while (end < s.size() && s[end] - s[end - 1] <= stray_gap) {++end;}
    if (end - begin > best_count) {best_count = end - begin; best = s[end - 1] - s[begin];}
    begin = end;
  }
  return best;
}

inline std::vector<StepBlockRing> stepBlockRings(
  const std::vector<double> & z, const std::vector<double> & v, double gap,
  std::size_t min_points = 3, const std::vector<int> * rows = nullptr, double stray_gap = 0.0)
{
  if (rows && rows->size() == z.size()) {
    // One ring per lidar row. Grouping by gaps in z (below) merges rows when the target is seen
    // corner-on from well above or below: a row's z then varies across the block by
    // depth spread * tan(elevation), which reaches the ring spacing (Jetson 2026-12-01: 86 mm *
    // tan(10 deg) = 15 mm against 17 mm, and all four lower-block rows came out as one ring).
    std::map<int, std::vector<std::size_t>> by_row;
    for (std::size_t i = 0; i < z.size(); ++i) {by_row[(*rows)[i]].push_back(i);}
    std::vector<StepBlockRing> rings;
    for (auto & entry : by_row) {
      if (entry.second.size() < min_points) {continue;}
      StepBlockRing ring;
      ring.indices = std::move(entry.second);
      std::vector<double> heights;
      for (const auto i : ring.indices) {heights.push_back(z[i]);}
      ring.z = stepBlockPercentile(heights, 0.5);
      ring.width = stepBlockRingWidth(ring.indices, v, stray_gap);
      rings.push_back(std::move(ring));
    }
    std::sort(rings.begin(), rings.end(), [](const StepBlockRing & a, const StepBlockRing & b) {return a.z < b.z;});
    return rings;
  }
  std::vector<std::size_t> order(z.size());
  std::iota(order.begin(), order.end(), 0);
  std::sort(order.begin(), order.end(),
    [&](std::size_t a, std::size_t b) {return z[a] < z[b];});
  std::vector<StepBlockRing> rings;
  for (std::size_t begin = 0; begin < order.size();) {
    std::size_t end = begin + 1;
    while (end < order.size() && z[order[end]] - z[order[end - 1]] <= 0.4 * gap) {++end;}
    if (end - begin >= min_points) {
      StepBlockRing ring;
      ring.indices.assign(order.begin() + begin, order.begin() + end);
      double lo = v[order[begin]], hi = lo;
      for (const auto i : ring.indices) {lo = std::min(lo, v[i]); hi = std::max(hi, v[i]);}
      const std::size_t middle = begin + (end - begin) / 2;
      ring.z = (end - begin) % 2 ? z[order[middle]] :
        0.5 * (z[order[middle - 1]] + z[order[middle]]);
      ring.width = hi - lo;
      rings.push_back(std::move(ring));
    }
    begin = end;
  }
  return rings;
}

// Structural ring constraints supply the estimate; widened tape intervals
// only bound the search. Missing structure falls back to the coarse tape bracket.
inline double estimateStepBlockZbase(
  const std::vector<double> & z, const std::vector<double> & v,
  double ztop, double zbot, double gap, double low_h = 0.10, double up_h = 0.08,
  double * span = nullptr, bool * step_found = nullptr, bool * coarse = nullptr,
  const std::vector<double> * depth = nullptr, const std::vector<int> * rows = nullptr,
  double * split = nullptr, double narrow_ratio = 0.0, double stray_gap = 0.0)
{
  double wide = -std::numeric_limits<double>::infinity();
  std::vector<double> narrow_rings;
  const auto rings = stepBlockRings(z, v, gap, 3, rows, stray_gap);
  // Width alone cannot always tell the two blocks apart: seen corner-on the 60 mm block spans
  // 85 mm, and edge snapping widens that past the 95 mm limit (Jetson 2026-12-01: 107-110 mm).
  // With the per-point depth along the viewing direction the set-back of the upper block is used
  // as well. Reference: the median depth of the rings that are wide by width.
  double wide_limit = 0.095;
  if (narrow_ratio > 0) {
    std::vector<double> widths;
    for (const auto & ring : rings) {if (ring.width > 0.095) {widths.push_back(ring.width);}}
    if (widths.size() >= 2) {wide_limit = std::max(wide_limit, narrow_ratio * stepBlockPercentile(widths, 0.75));}
  }
  std::vector<double> ring_depth(rings.size(), 0.0);
  double lower_depth = std::numeric_limits<double>::quiet_NaN(), lower_width = 0.0;
  if (depth && depth->size() == z.size()) {
    std::vector<double> wide_depths, wide_widths;
    for (std::size_t i = 0; i < rings.size(); ++i) {
      std::vector<double> d;
      for (const auto j : rings[i].indices) {d.push_back((*depth)[j]);}
      ring_depth[i] = stepBlockPercentile(d, 0.5);
      if (rings[i].width > wide_limit) {wide_depths.push_back(ring_depth[i]); wide_widths.push_back(rings[i].width);}
    }
    if (wide_depths.size() >= 2) {
      lower_depth = stepBlockPercentile(wide_depths, 0.5);
      lower_width = stepBlockPercentile(wide_widths, 0.75);
    }
  }
  for (std::size_t i = 0; i < rings.size(); ++i) {
    const auto & ring = rings[i];
    if (std::isfinite(lower_depth)) {
      // Nearer than the lower block's face: neither block can be there (a rod, a hand, a cable).
      if (ring_depth[i] < lower_depth - 0.02) {continue;}
      // Over the fixed limit, but clearly set back behind the lower block's face and clearly
      // narrower than the lower block: it is the upper block. (Rows on the lower block's own top
      // face, seen from above, are set back too but as wide as the block; they stay "wide".)
      if (ring.width > 0.095 && ring_depth[i] > lower_depth + 0.02 && ring.width < 0.8 * lower_width) {
        narrow_rings.push_back(ring.z); continue;
      }
    }
    if (ring.width > wide_limit) {wide = ring.z;} else {narrow_rings.push_back(ring.z);}
  }
  if (std::getenv("STEP_BLOCK_RING_DUMP")) {   // diagnostic: one line per ring on stderr
    std::fprintf(stderr, "RINGS ztop=%.3f zbot=%.3f gap=%.4f wide_limit=%.3f lower_depth=%.3f lower_width=%.3f |", ztop, zbot, gap, wide_limit, lower_depth, lower_width);
    for (std::size_t i = 0; i < rings.size(); ++i) {
      std::fprintf(stderr, " z=%.3f w=%.3f d=%.3f n=%zu;", rings[i].z, rings[i].width, ring_depth[i], rings[i].indices.size());
    }
    std::fprintf(stderr, " -> wide_top=%.3f\n", wide);
  }
  const auto next_narrow = std::upper_bound(narrow_rings.begin(), narrow_rings.end(), wide);
  const bool boundary = std::isfinite(wide) && next_narrow != narrow_rings.end();
  if (step_found) {*step_found = boundary;}
  if (split) {*split = boundary ? 0.5 * (wide + *next_narrow) : std::numeric_limits<double>::quiet_NaN();}
  constexpr double tol = 0.004, tape_tol = 0.02;
  // Not ztop - tape_tol: up close the tape reads short and its top sits up to 6 cm high (2026-12-15, 0.7 m), so it only bounds from above.
  const double tape_lo = zbot + 0.05 - gap - tape_tol;
  const double tape_hi = std::min(ztop + gap + tape_tol, zbot + 0.05 + tape_tol);
  // Tape bounds only validate the structural search; never shift its midpoint.
  for (int attempt = 0; attempt < 2; ++attempt) {
    double lo = -std::numeric_limits<double>::infinity();
    double hi = std::numeric_limits<double>::infinity();
    if (boundary) {lo = wide - low_h - tol; hi = *next_narrow - low_h + tol;}
    if (attempt == 0 && !narrow_rings.empty()) {
      const double top = narrow_rings.back() - low_h - up_h;
      lo = std::max(lo, top - tol); hi = std::min(hi, top + gap + tol);
    }
    if (std::isfinite(lo) && std::isfinite(hi) && lo <= hi &&
      lo <= tape_hi && hi >= tape_lo)
    {
      if (span) {*span = hi - lo;}
      if (coarse) {*coarse = false;}
      return 0.5 * (lo + hi);
    }
  }
  if (span) {*span = gap;}
  if (coarse) {*coarse = true;}
  return ztop + 0.5 * gap;
}

using StepBlockFitVector = std::array<double, 5>;
struct StepBlockFit
{
  StepBlockFitVector x{};
  double cost = std::numeric_limits<double>::infinity();
};

inline double stepBlockSquareCost(
  const Cloud & points, double cx, double cy, double yaw, double side, double cap)
{
  const double ct = std::cos(yaw), st = std::sin(yaw);
  double sum = 0.0;
  for (const auto & q : points) {
    const double dx = q.x - cx, dy = q.y - cy;
    const double e = std::max(std::abs(dx * ct + dy * st),
        std::abs(-dx * st + dy * ct)) - side / 2.0;
    sum += std::min(e * e, cap * cap);
  }
  return sum;
}

// Port of the prototype's hand-rolled Nelder-Mead, including its inside
// contraction rule (which deliberately differs from scipy's implementation).
template<typename Cost>
inline StepBlockFit minimizeStepBlock(Cost cost, const StepBlockFitVector & x0)
{
  std::array<StepBlockFit, 6> simplex;
  for (std::size_t i = 0; i < simplex.size(); ++i) {
    simplex[i].x = x0;
    if (i > 0) {simplex[i].x[i - 1] += i == 5 ? 5.0 * M_PI / 180.0 : 0.01;}
    simplex[i].cost = cost(simplex[i].x);
  }
  for (int iteration = 0; iteration < 2000; ++iteration) {
    std::stable_sort(simplex.begin(), simplex.end(),
      [](const StepBlockFit & a, const StepBlockFit & b) {return a.cost < b.cost;});
    double spread = 0.0;
    for (std::size_t i = 1; i < simplex.size(); ++i) {
      for (std::size_t j = 0; j < 5; ++j) {
        spread = std::max(spread, std::abs(simplex[i].x[j] - simplex[0].x[j]));
      }
    }
    if (spread < 1e-4 && std::abs(simplex[5].cost - simplex[0].cost) < 1e-9) {break;}
    StepBlockFitVector centre{};
    for (std::size_t i = 0; i < 5; ++i) {
      for (std::size_t j = 0; j < 5; ++j) {centre[j] += simplex[i].x[j] / 5.0;}
    }
    auto trial = [&](double factor) {
        StepBlockFit t;
        for (std::size_t j = 0; j < 5; ++j) {
          t.x[j] = centre[j] + factor * (centre[j] - simplex[5].x[j]);
        }
        t.cost = cost(t.x);
        return t;
      };
    const auto reflected = trial(1.0);
    if (reflected.cost < simplex[0].cost) {
      const auto expanded = trial(2.0);
      simplex[5] = expanded.cost < reflected.cost ? expanded : reflected;
    } else if (reflected.cost < simplex[4].cost) {
      simplex[5] = reflected;
    } else {
      const auto contracted = trial(-0.5);
      if (contracted.cost < simplex[5].cost) {
        simplex[5] = contracted;
      } else {
        for (std::size_t i = 1; i < simplex.size(); ++i) {
          for (std::size_t j = 0; j < 5; ++j) {
            simplex[i].x[j] = simplex[0].x[j] + 0.5 * (simplex[i].x[j] - simplex[0].x[j]);
          }
          simplex[i].cost = cost(simplex[i].x);
        }
      }
    }
  }
  return *std::min_element(simplex.begin(), simplex.end(),
    [](const StepBlockFit & a, const StepBlockFit & b) {return a.cost < b.cost;});
}

inline StepBlockFit fitStepBlock(
  const Cloud & lower, const Cloud & upper, const Eigen::Vector2d & away,
  const StepBlockParams & p, const StepBlockResult * prior, bool & warm_started)
{
  warm_started = false;
  const auto cost = [&](const StepBlockFitVector & x) {
      return stepBlockSquareCost(lower, x[0], x[1], x[4], p.low_side, p.fit_cap) +
             stepBlockSquareCost(upper, x[2], x[3], x[4], p.up_side, p.fit_cap);
    };
  StepBlockFit best;
  if (lower.empty() || upper.empty()) {return best;}
  if (prior) {
    best = minimizeStepBlock(cost,
      {prior->cl.x(), prior->cl.y(), prior->cu.x(), prior->cu.y(), prior->yaw});
    if (best.cost / (lower.size() + upper.size()) <= p.warm_rms_ok * p.warm_rms_ok) {
      warm_started = true;
      return best;
    }
  }
  best = StepBlockFit{};  // Failed warm gate: choose the best of the four cold starts.
  Eigen::Vector2d cl = Eigen::Vector2d::Zero(), cu = Eigen::Vector2d::Zero();
  for (const auto & q : lower) {cl += Eigen::Vector2d(q.x, q.y);}
  for (const auto & q : upper) {cu += Eigen::Vector2d(q.x, q.y);}
  cl = cl / lower.size() + 0.4 * p.low_side * away;
  cu = cu / upper.size() + 0.4 * p.up_side * away;
  for (const double degrees : {0.0, 22.5, 45.0, 67.5}) {
    const auto fit = minimizeStepBlock(cost,
      {cl.x(), cl.y(), cu.x(), cu.y(), degrees * M_PI / 180.0});
    if (fit.cost < best.cost) {best = fit;}
  }
  return best;
}

inline bool pinStepBlockZbase(
  const Cloud & above, const std::vector<double> & z, const std::vector<double> & v,
  double gap, const StepBlockFit & fit, const StepBlockParams & p, double & zbase,
  const std::vector<uint8_t> * edge_flags = nullptr, const std::vector<int> * rows = nullptr)
{
  const auto rings = stepBlockRings(z, v, gap, 2, rows);
  std::vector<double> pins, lower_pins;
  const double ct = std::cos(fit.x[4]), st = std::sin(fit.x[4]);
  auto distance = [&](const pcl::PointXYZI & q, int centre, double side) {
      const double dx = q.x - fit.x[centre], dy = q.y - fit.x[centre + 1];
      return std::max(std::abs(dx * ct + dy * st), std::abs(-dx * st + dy * ct)) - side / 2;
    };
  // Refine with fitted vertical faces. A lower-face witness must lie below
  // the estimated transition; noisy upper-face returns can coincide with the
  // lower outline because the keyed blocks nearly share one side plane.
  // Require adjacent-ring witnesses: a missing upper face ring otherwise
  // raises the refined midpoint by half a ring.
  double expected_base = zbase;
  double low_top = -std::numeric_limits<double>::infinity();
  double up_bottom = std::numeric_limits<double>::infinity();
  double up_top = -std::numeric_limits<double>::infinity();
  for (const auto & q : above) {
    const double dl = distance(q, 0, p.low_side), du = distance(q, 2, p.up_side);
    if (std::abs(dl) < 0.004 && du > 0.004 && q.z < zbase + p.low_h) {
      low_top = std::max(low_top, static_cast<double>(q.z));
    }
    if (std::abs(du) < 0.004 && q.z > zbase + p.low_h - gap) {
      up_bottom = std::min(up_bottom, static_cast<double>(q.z));
      up_top = std::max(up_top, static_cast<double>(q.z));
    }
  }
  if (std::isfinite(low_top) && std::isfinite(up_bottom) &&
    up_bottom - low_top <= 1.5 * gap) {
    const double lo = std::max(low_top - p.low_h, up_top - p.low_h - p.up_h);
    const double hi = std::min(up_bottom - p.low_h, up_top + gap - p.low_h - p.up_h);
    if (lo <= hi) {
      expected_base = 0.5 * (lo + hi);
      zbase = expected_base;
    }
  }
  for (std::size_t j = 0; j < rings.size(); ++j) {
    const auto & ring = rings[j];
    const bool lower = ring.z < expected_base + p.low_h + 0.5 * p.up_h;
    std::vector<double> interior_z, rim_z;
    bool interior_nonedge = true;
    for (const auto i : ring.indices) {
      const auto & q = above[i];
      if (distance(q, lower ? 0 : 2, lower ? p.low_side : p.up_side) < -p.pin_inside &&
        (!lower || distance(q, 2, p.up_side) > 0.004))
      {
        interior_z.push_back(z[i]);
        interior_nonedge = interior_nonedge && edge_flags && !(*edge_flags)[i];
      }
      if (distance(q, 0, p.low_side) > p.pin_inside &&
        std::hypot(q.x - fit.x[0], q.y - fit.x[1]) < 0.0825 - p.pin_inside) {rim_z.push_back(z[i]);}
    }
    const bool two_point_pin = interior_z.size() == 2 && interior_nonedge &&
      std::abs(interior_z[0] - interior_z[1]) <= 0.004 &&
      std::abs(stepBlockPercentile(interior_z, 0.5) -
      (expected_base + p.low_h + (lower ? 0.0 : p.up_h))) < gap;
    // An interior ring is not automatically a horizontal face: base returns
    // and noisy vertical faces also fall inside the fitted footprint.
    const double expected_top = expected_base + p.low_h + (lower ? 0.0 : p.up_h);
    const bool height_matches = std::abs(stepBlockPercentile(interior_z, 0.5) - expected_top) <= gap / 2;
    if (height_matches && (interior_z.size() >= 3 || two_point_pin)) {
      const double pin_z = stepBlockPercentile(interior_z, 0.5);
      if (lower) {
        lower_pins.push_back(pin_z - p.low_h);
        pins.push_back(lower_pins.back());
      } else {
        pins.push_back(pin_z - p.low_h - p.up_h);
      }
    }
    if (j == 0 && rim_z.size() >= 3 &&
      std::abs(stepBlockPercentile(rim_z, 0.5) - expected_base) <= gap / 2) {pins.push_back(stepBlockPercentile(rim_z, 0.5));}
  }
  if (pins.empty()) {return false;}
  const auto bounds = std::minmax_element(pins.begin(), pins.end());
  if (*bounds.second - *bounds.first <= 0.006) {zbase = stepBlockPercentile(pins, 0.5);}
  else if (!lower_pins.empty()) {
    zbase = *std::min_element(lower_pins.begin(), lower_pins.end(),
      [&](double a, double b) {return std::abs(a - expected_base) < std::abs(b - expected_base);});
  }
  else {return false;}
  return true;
}

// The dark strips stuck on the reflective band, for telling two agents apart (2026-12-21: one strip
// every 20 deg on agent 1, every 45 deg on agent 2). In each lidar row across the band the strips
// are found and the sideways distance between neighbouring ones taken: 24-32 mm on agent 1 and
// 61-65 mm on agent 2, from 0.45 m to 2.1 m. A strip is a dip of the row below the band beside it
// and a rise as far again, by a small share: where the band is brightest the 14 mm strips of
// agent 1 dip only 5-10 % (1.55 m and 2.1 m) while those towards its edges dip 40 %, so a deep-dip
// rule saw every other strip and read agent 2. Fixed reflectivities are no use either: the same
// band read 15-25 higher half an hour later. Nor is the count of bright stretches, which falls
// with range. Sideways positions only: the range of the band reads short.
// Returns the median spacing (0: no row showed two strips); `blocks` is the most stretches seen
// in one row, `widest` the longest lit span of a row without any strip.
inline double stepBlockTapePitch(
  const OrganizedCloud & cloud, const std::vector<std::size_t> & roi, const StepBlockParams & p,
  const Eigen::Vector2d & centre, int & blocks, double & widest)
{
  constexpr double radius = 0.0825;   // base cylinder
  const double dip = p.tape_strip_depth;
  const double range = centre.norm(), toward = std::atan2(centre.y(), centre.x());
  const double column = 2 * M_PI / cloud.width * range;
  std::map<int, std::vector<std::pair<double, double>>> rows;   // row -> (sideways position, reflectivity)
  for (const auto i : roi) {
    if (std::hypot(cloud.x[i], cloud.y[i]) > range + radius) {continue;}
    const double side = (range - 0.07) *
      std::sin(std::remainder(std::atan2(cloud.y[i], cloud.x[i]) - toward, 2 * M_PI));
    if (std::abs(side) <= radius + 0.02) {rows[static_cast<int>(i / cloud.width)].push_back({side, cloud.refl[i]});}
  }
  std::vector<double> spacing;
  blocks = 0; widest = 0.0;
  for (auto & row : rows) {
    auto & pts = row.second;
    if (std::count_if(pts.begin(), pts.end(),
      [&](const std::pair<double, double> & q) {return q.second >= p.anchor_refl_min;}) < 2) {continue;}
    std::sort(pts.begin(), pts.end());
    // Close up a column is 1.3 mm and single returns speckle: each is averaged over 8 mm
    // (5 mm left false strips on agent 2 at 0.45 m). Beyond 1.3 m a column is wider than that.
    std::vector<double> v(pts.size());
    for (std::size_t i = 0; i < pts.size(); ++i) {
      double sum = 0.0; int n = 0;
      for (std::size_t j = 0; j < pts.size(); ++j) {
        if (std::abs(pts[j].first - pts[i].first) <= 0.004) {sum += pts[j].second; ++n;}
      }
      v[i] = sum / n;
    }
    // The lit part of the row, then its strips: a fall of `dip` from the highest return since the
    // last strip, followed by a rise of `dip` from the lowest return since that fall.
    const double top = *std::max_element(v.begin(), v.end());
    std::size_t a = 0, b = v.size() - 1;
    while (v[a] < 0.5 * top) {++a;}
    while (v[b] < 0.5 * top) {--b;}
    std::vector<double> strips;
    bool falling = false;
    double high = v[a], low = 0.0;
    std::size_t low_at = a;
    for (std::size_t i = a; i <= b; ++i) {
      if (!falling) {
        if (v[i] > high) {high = v[i];} else if (v[i] <= high * (1 - dip)) {low = v[i]; low_at = i; falling = true;}
      } else if (v[i] < low) {low = v[i]; low_at = i;} else if (v[i] >= low / (1 - dip)) {
        strips.push_back(pts[low_at].first); high = v[i]; falling = false;
      }
    }
    blocks = std::max(blocks, static_cast<int>(strips.size()) + 1);
    if (strips.empty()) {widest = std::max(widest, pts[b].first - pts[a].first + column);}
    for (std::size_t k = 1; k < strips.size(); ++k) {spacing.push_back(strips[k] - strips[k - 1]);}
  }
  return spacing.empty() ? 0.0 : stepBlockPercentile(spacing, 0.5);
}

// One already-tracked target, for detectStepBlocks: where it was last seen, its pose prior (may be
// null once it has aged out) and its own height lock.
struct StepBlockTrackRef
{
  Eigen::Vector2d xy = Eigen::Vector2d::Zero();
  const StepBlockResult * prior = nullptr;
  StepBlockZbaseLock * lock = nullptr;
};

// Shared implementation. Single-target mode (tracks == nullptr) is the original behaviour: the
// candidate near the prior is tried first and returned as soon as it is valid. Multi-target mode
// evaluates every candidate with the prior and height lock of the track it lies nearest to (within
// prior_gate_xy) and appends all of them to *all; the caller associates and updates the locks.
// Looks for the matte strip in the reflective band around the base: in each lidar row, a run of
// dark returns with band returns on both sides whose width on the cylinder fits the strip. Only
// the sideways position of the returns is used (their range reads up to 35 mm short next to the
// band). Returns the number of rows that agree and, through `heading`, the direction of the
// block's +x, which is opposite the strip.
inline int stepBlockTapeGap(
  const OrganizedCloud & cloud, const std::vector<std::size_t> & roi, const StepBlockParams & p,
  const Eigen::Vector2d & centre, double & heading)
{
  constexpr double radius = 0.0825;   // base cylinder
  const double range = centre.norm(), toward = std::atan2(centre.y(), centre.x());
  const double column = 2 * M_PI / cloud.width * range;
  std::map<int, std::vector<std::pair<double, double>>> rows;   // row -> (sideways position, reflectivity)
  for (const auto i : roi) {
    if (std::hypot(cloud.x[i] - centre.x(), cloud.y[i] - centre.y()) > radius + 0.06) {continue;}
    const double azimuth = std::remainder(std::atan2(cloud.y[i], cloud.x[i]) - toward, 2 * M_PI);
    rows[static_cast<int>(i / cloud.width)].push_back({(range - 0.07) * std::sin(azimuth), cloud.refl[i]});
  }
  std::vector<double> found;
  for (auto & row : rows) {
    auto & pts = row.second;
    std::sort(pts.begin(), pts.end());
    const auto band = [&](const std::pair<double, double> & q) {return q.second >= p.anchor_refl_min;};
    if (std::count_if(pts.begin(), pts.end(), band) < 6) {continue;}
    const auto neighbours = [&](std::size_t a, std::size_t b) {return pts[b].first - pts[a].first < 1.6 * column;};
    double best_width = 0, best_centre = 0;
    for (std::size_t a = 1; a + 1 < pts.size(); ++a) {
      if (pts[a].second > p.tape_gap_refl_max || pts[a - 1].second <= p.tape_gap_refl_max) {continue;}
      std::size_t b = a;
      while (b + 1 < pts.size() && pts[b + 1].second <= p.tape_gap_refl_max && neighbours(b, b + 1)) {++b;}
      // A run that ends at missing returns may be something in front of the band, not the strip.
      const bool bounded = b + 1 < pts.size() && neighbours(a - 1, a) && neighbours(b, b + 1) &&
        std::any_of(pts.begin(), pts.begin() + a, band) && std::any_of(pts.begin() + b + 1, pts.end(), band);
      if (bounded && b - a + 1 >= 3) {
        const double from = std::asin(std::clamp((pts[a].first - column / 2) / radius, -1.0, 1.0));
        const double to = std::asin(std::clamp((pts[b].first + column / 2) / radius, -1.0, 1.0));
        // 40 mm on the 518 mm circumference is 28 deg; a tape seam is about 10.
        if (to - from > 18 * M_PI / 180 && to - from < 45 * M_PI / 180 && to - from > best_width) {
          best_width = to - from; best_centre = (from + to) / 2;
        }
      }
      a = b;
    }
    if (best_width > 0) {found.push_back(best_centre);}
  }
  if (found.size() < 2) {return 0;}
  const double middle = stepBlockPercentile(found, 0.5);
  const auto agree = std::count_if(found.begin(), found.end(),
    [&](double v) {return std::abs(v - middle) < 12 * M_PI / 180;});
  // A point of the cylinder seen `middle` to the side lies in direction toward + pi - middle from
  // its centre: that is the back, so +x points along toward - middle.
  heading = std::remainder(toward - middle, 2 * M_PI);
  return agree >= 2 ? static_cast<int>(agree) : 0;
}

inline StepBlockResult detectStepBlockImpl(
  const OrganizedCloud & cloud, const StepBlockParams & p,
  const StepBlockResult * single_prior, StepBlockZbaseLock * single_lock,
  const std::vector<StepBlockTrackRef> * tracks, std::vector<StepBlockResult> * all)
{
  if (single_lock) {single_lock->advance(p);}
  if (tracks) {for (const auto & t : *tracks) {if (t.lock) {t.lock->advance(p);}}}
  using Clock = std::chrono::steady_clock;
  const auto start = Clock::now();
  auto elapsed = [](const Clock::time_point & t) {
      return std::chrono::duration<double, std::micro>(Clock::now() - t).count();
    };
  StepBlockResult best;
  StepBlockTimings timing;
  const auto n = cloud.valid.size();
  if (cloud.width <= 0 || cloud.height <= 0 ||
    n != static_cast<std::size_t>(cloud.width) * cloud.height ||
    cloud.x.size() != n || cloud.y.size() != n || cloud.z.size() != n ||
    cloud.refl.size() != n || cloud.range.size() != n)
  {
    best.verdict = "invalid organized cloud";
    best.timings.total_us = elapsed(start);
    return best;
  }
  if (single_prior && !single_prior->valid) {single_prior = nullptr;}
  std::vector<std::size_t> coarse;
  coarse.reserve(n);
  for (std::size_t i = 0; i < n; ++i) {
    if (cloud.valid[i] && cloud.z[i] >= p.preprocess.z_min &&
      cloud.z[i] <= p.preprocess.z_max &&
      (p.preprocess.max_range <= 0.0 || cloud.range[i] <= p.preprocess.max_range))
    {coarse.push_back(i);}
  }
  timing.crop_us = elapsed(start);
  auto stage = Clock::now();
  // Filled per candidate below, for its ROI points only: nothing reads an edge flag outside a ROI.
  std::vector<uint8_t> edges(n, 0);
  timing.edge_us = elapsed(stage);
  stage = Clock::now();
  auto seeds = Cloud::Ptr(new Cloud());
  StepBlockParams original = p;
  original.edge_mode = 0;
  for (const auto i : coarse) {
    const double r = std::hypot(cloud.x[i], cloud.y[i]);
    if (cloud.refl[i] >= p.anchor_refl_min && r > 0.3 && r < 3.5 &&
      cloud.z[i] >= -1.0 && cloud.z[i] <= 0.5)
    {seeds->push_back(stepBlockPoint(cloud, i, edges, original));}
  }
  struct Candidate {Anchor anchor; double front, ztop, zbot; int index;};
  std::vector<Candidate> candidates;
  const auto clusters = anchorClusters(seeds, p.anchor_cluster_tol, p.anchor_min_points);
  for (std::size_t i = 0; i < clusters.size(); ++i) {
    Anchor a;
    if (!computeAnchor(clusters[i], 3, p.anchor_z_percentile, a)) {continue;}
    std::vector<double> ranges;
    double ztop = -std::numeric_limits<double>::infinity();
    double zbot = std::numeric_limits<double>::infinity();
    for (const auto & q : *clusters[i]) {
      ranges.push_back(std::hypot(q.x, q.y));
      ztop = std::max(ztop, static_cast<double>(q.z));
      zbot = std::min(zbot, static_cast<double>(q.z));
    }
    candidates.push_back({a, stepBlockPercentile(ranges, 0.05), ztop, zbot, static_cast<int>(i)});
  }
  auto near = [&](const Candidate & c, const StepBlockResult * q) {
      return q && std::hypot(c.anchor.x - q->base_center.x(),
        c.anchor.y - q->base_center.y()) <= p.prior_gate_xy;
    };
  if (single_prior && !tracks) {
    std::stable_partition(candidates.begin(), candidates.end(),
      [&](const Candidate & c) {return near(c, single_prior);});
  }
  timing.seed_us = elapsed(stage);
  int evaluated = 0;
  std::string candidate_verdicts;
  for (const auto & candidate : candidates) {
    ++evaluated;
    stage = Clock::now();
    StepBlockResult r;
    r.candidate_index = candidate.index;
    const auto & a = candidate.anchor;
    // The prior and height lock this candidate is evaluated with.
    const StepBlockResult * prior = single_prior;
    StepBlockZbaseLock * zbase_lock = single_lock;
    if (tracks) {
      prior = nullptr; zbase_lock = nullptr;
      double nearest = p.prior_gate_xy;
      for (std::size_t t = 0; t < tracks->size(); ++t) {
        const double d = std::hypot(a.x - (*tracks)[t].xy.x(), a.y - (*tracks)[t].xy.y());
        if (d <= nearest) {
          nearest = d; r.track_index = static_cast<int>(t);
          prior = (*tracks)[t].prior && (*tracks)[t].prior->valid ? (*tracks)[t].prior : nullptr;
          zbase_lock = (*tracks)[t].lock;
        }
      }
    }
    auto near_prior = [&](const Candidate & c) {return near(c, prior);};
    const double range = std::hypot(a.x, a.y);
    double ct = a.x / range, st = a.y / range;
    std::vector<std::size_t> roi;
    Cloud above;
    std::vector<uint8_t> above_edges;
    std::vector<double> above_z, above_v, above_d, width_v;
    std::vector<int> above_row;
    for (const auto i : coarse) {
      // Check ORIGINAL range before snapping: background pixels cannot enter the ROI.
      const double xy = std::hypot(cloud.x[i], cloud.y[i]);
      const double roi_half = p.roi_half_near > 0 && a.x * a.x + a.y * a.y < p.roi_near_range * p.roi_near_range ?
        p.roi_half_near : p.roi_half;
      if (std::abs(cloud.x[i] - a.x) >= roi_half ||
        std::abs(cloud.y[i] - a.y) >= roi_half ||
        xy <= candidate.front - p.roi_range_behind ||
        xy >= candidate.front + p.roi_range_depth || cloud.z[i] >= a.z + p.roi_z_cap)
      {continue;}
      edges[i] = stepBlockEdge(cloud, i, p.edge_tau);
      roi.push_back(i);
      r.roi_idx.push_back(static_cast<int>(i));
      r.roi_edge.push_back(edges[i]);
      r.roi_band.push_back(cloud.refl[i] >= p.anchor_refl_min ? 3 : edges[i] ? 4 : 0);
      const auto q = stepBlockPoint(cloud, i, edges, original);
      if (edges[i]) {r.edges.push_back(q);}
      if (cloud.refl[i] >= p.anchor_refl_min) {r.tape.push_back(q);} else if (q.z > a.z + 0.005) {
        above.push_back(q);
        above_edges.push_back(edges[i]);
        above_z.push_back(cloud.z[i]);
        above_row.push_back(static_cast<int>(i / cloud.width));
        above_v.push_back(-cloud.x[i] * st + cloud.y[i] * ct);
        above_d.push_back(cloud.x[i] * ct + cloud.y[i] * st);
      }
      if (cloud.z[i] > a.z + 0.02 && cloud.z[i] < a.z + 0.10) {
        width_v.push_back(-cloud.x[i] * st + cloud.y[i] * ct);
      }
    }
    // Derive precise fit direction and ring spacing solely from body returns.
    double ring_gap = 0.0122 * range;
    if (!above.empty()) {
      Eigen::Vector2d body = Eigen::Vector2d::Zero();
      std::vector<double> body_ranges;
      for (const auto & q : above) {
        body += Eigen::Vector2d(q.x, q.y);
        body_ranges.push_back(std::hypot(q.x, q.y));
      }
      body.normalize(); ct = body.x(); st = body.y();
      ring_gap = 0.0122 * stepBlockPercentile(body_ranges, 0.5);
      above_v.clear(); above_d.clear();
      for (const auto & q : above) {above_v.push_back(-q.x * st + q.y * ct); above_d.push_back(q.x * ct + q.y * st);}
    }
    r.roi_count = roi.size(); r.tape_count = r.tape.size();
    r.above_count = above_z.size(); r.edge_count = r.edges.size();
    const double width = stepBlockPercentile(width_v, 0.95) - stepBlockPercentile(width_v, 0.05);
    const bool structure = above_z.size() >= static_cast<std::size_t>(std::max(1, p.min_above_pts)) &&
      *std::max_element(above_z.begin(), above_z.end()) -
      *std::min_element(above_z.begin(), above_z.end()) >= 0.08 && width >= 0.08 && width <= 0.20;
    if (std::getenv("STEP_BLOCK_COARSE_DUMP") && !above_z.empty()) {   // diagnostic
      std::fprintf(stderr, "COARSE cand=%d tape=%zu range=%.3f above=%zu width=%.4f p05=%.4f p95=%.4f min=%.4f max=%.4f zext=%.4f\n",
        candidate.index, r.tape.size(), std::hypot(a.x, a.y), above_z.size(), width,
        stepBlockPercentile(width_v, 0.05), stepBlockPercentile(width_v, 0.95),
        *std::min_element(width_v.begin(), width_v.end()), *std::max_element(width_v.begin(), width_v.end()),
        *std::max_element(above_z.begin(), above_z.end()) - *std::min_element(above_z.begin(), above_z.end()));
    }
    r.verdict = above_z.size() < static_cast<std::size_t>(std::max(1, p.min_above_pts)) ?
      "reject above count" : width < 0.08 || width > 0.20 ?
      "reject coarse width" : "reject above extent";
    // The upper box stands inside the lower box's outline, so nothing outside it belongs to the block: a wall
    // behind or beside the block at the upper box's height read as a wide upper box (2026-12-15, floating,
    // wall 0.18 m behind). Across the line of sight and along it, from the lower band's own returns.
    struct Outline
    {
      bool ok = false;
      double v_lo = 0, v_hi = 0, d_lo = 0, d_hi = 0;
      bool has(double v, double d) const {return v >= v_lo && v <= v_hi && d >= d_lo && d <= d_hi;}
    };
    auto lower_outline = [&]() {
        Outline o;
        if (p.upper_outline_tol <= 0 || r.lower.size() < 10) {return o;}
        std::vector<double> v, d;
        for (const auto & q : r.lower) {v.push_back(-q.x * st + q.y * ct); d.push_back(q.x * ct + q.y * st);}
        o.v_lo = stepBlockPercentile(v, 0.05) - p.upper_outline_tol;
        o.v_hi = stepBlockPercentile(v, 0.95) + p.upper_outline_tol;
        o.d_lo = stepBlockPercentile(d, 0.05) - p.upper_outline_tol;
        o.d_hi = o.d_lo + p.low_side + 2 * p.upper_outline_tol;   // the far end of the upper box's side face
        o.ok = true;
        return o;
      };
    auto split_bands = [&](const StepBlockFit * clean_fit = nullptr) {
        // A noisy outline cannot decide whether a same-ring jump is a mixed
        // pixel. Require fit uncertainty below the 4 mm membership tolerance.
        const bool trusted_snap = clean_fit && clean_fit->cost <=
          (r.lower_count + r.upper_count) * 0.004 * 0.004;
        r.lower.clear(); r.upper.clear();
        std::vector<std::size_t> upper_j;
        for (std::size_t j = 0; j < roi.size(); ++j) {
          const auto i = roi[j];
          r.roi_band[j] = cloud.refl[i] >= p.anchor_refl_min ? 3 : edges[i] ? 4 : 0;
          if (r.roi_band[j] == 3) {continue;}
          if (clean_fit && p.lower_footprint_tol > 0) {
            const auto raw = stepBlockPoint(cloud, i, edges, original);
            if (raw.z > r.zbase - p.trim && raw.z < r.zbase + p.low_h) {
              const double dx = raw.x - clean_fit->x[0], dy = raw.y - clean_fit->x[1];
              const double c = std::cos(clean_fit->x[4]), s = std::sin(clean_fit->x[4]);
              if (std::max(std::abs(dx * c + dy * s), std::abs(-dx * s + dy * c)) >
                p.low_side / 2 + p.lower_footprint_tol)
              {r.roi_band[j] = 0; continue;}
            }
          }
          if (p.edge_mode == 1 && edges[i]) {continue;}
          // Establish the outline from original returns before deciding whether
          // a discontinuity is a mixed pixel or a genuine target edge.
          auto q = stepBlockPoint(cloud, i, edges, trusted_snap ? p : original);
          if (trusted_snap && p.edge_mode == 2 && edges[i]) {
            const auto raw = stepBlockPoint(cloud, i, edges, original);
            const double c = std::cos(clean_fit->x[4]), s = std::sin(clean_fit->x[4]);
            const bool upper = raw.z > r.zbase + p.low_h;
            const int centre = upper ? 2 : 0;
            const double side = upper ? p.up_side : p.low_side;
            const double raw_range = std::hypot(raw.x, raw.y);
            const double ox = -clean_fit->x[centre] * c - clean_fit->x[centre + 1] * s;
            const double oy = clean_fit->x[centre] * s - clean_fit->x[centre + 1] * c;
            const double dx = (raw.x * c + raw.y * s) / raw_range;
            const double dy = (-raw.x * s + raw.y * c) / raw_range;
            double near = 0.0, far = std::numeric_limits<double>::infinity();
            for (const auto & axis : {std::array<double, 2>{ox, dx}, {oy, dy}}) {
              if (std::abs(axis[1]) < 1e-12) {
                if (std::abs(axis[0]) > side / 2) {far = -1.0;}
              } else {
                double a = (-side / 2 - axis[0]) / axis[1];
                double b = (side / 2 - axis[0]) / axis[1];
                if (a > b) {std::swap(a, b);}
                near = std::max(near, a); far = std::min(far, b);
              }
            }
            if (near > far || raw_range - near <= p.edge_tau / 2 ||
              std::abs(std::hypot(q.x, q.y) - near) >= 0.015) {q = raw;}
          }
          const double uncertainty = clean_fit && !r.zbase_pinned && !r.zbase_from_lock ?
            std::min(2 * p.trim, 0.5 * r.zbase_span) : 0.0;
          const bool ring_split = p.band_split_rings && std::isfinite(r.split_z) &&
            !r.zbase_pinned && !r.zbase_from_lock;
          const double lower_top = ring_split ? r.split_z : r.zbase + p.low_h - p.trim;
          const double upper_bottom = ring_split ? r.split_z : r.zbase + p.low_h + p.trim - uncertainty;
          if (q.z > r.zbase + p.trim - uncertainty && q.z < lower_top) {
            bool lower_face = true;
            if (clean_fit && q.z <= r.zbase + p.trim) {
              const double dx = q.x - clean_fit->x[0], dy = q.y - clean_fit->x[1];
              const double c = std::cos(clean_fit->x[4]), s = std::sin(clean_fit->x[4]);
              lower_face = std::abs(std::max(std::abs(dx * c + dy * s),
                std::abs(-dx * s + dy * c)) - p.low_side / 2) <= 0.015;
            }
            if (lower_face) {r.lower.push_back(q); r.roi_band[j] = 1;}
          }
          if (q.z > upper_bottom &&
            q.z < r.zbase + p.low_h + p.up_h + 0.005 + (ring_split ? 0.5 * r.zbase_span : 0.0)) {
            // Reject transition-ring returns inconsistent with the first upper fit.
            if (clean_fit && std::abs(q.z - (r.zbase + p.low_h)) < ring_gap) {
              const double dx = q.x - clean_fit->x[2], dy = q.y - clean_fit->x[3];
              const double c = std::cos(clean_fit->x[4]), s = std::sin(clean_fit->x[4]);
              if (std::abs(std::max(std::abs(dx * c + dy * s), std::abs(-dx * s + dy * c)) -
                p.up_side / 2) > 0.015) {continue;}
            }
            r.upper.push_back(q); r.roi_band[j] = 2; upper_j.push_back(j);
          }
        }
        if (const auto o = lower_outline(); o.ok) {
          Cloud kept;
          std::vector<std::size_t> kept_j;
          for (std::size_t k = 0; k < r.upper.size(); ++k) {
            if (!o.has(-r.upper[k].x * st + r.upper[k].y * ct, r.upper[k].x * ct + r.upper[k].y * st)) {
              r.roi_band[upper_j[k]] = 0; continue;
            }
            kept.push_back(r.upper[k]); kept_j.push_back(upper_j[k]);
          }
          r.upper = kept; upper_j = kept_j;
        }
        if (p.upper_ring_width_max > 0 && !r.upper.empty()) {
          std::map<std::size_t, std::vector<double>> ring_v;       // row -> positions across the line of sight
          for (std::size_t k = 0; k < r.upper.size(); ++k) {
            ring_v[roi[upper_j[k]] / cloud.width].push_back(-r.upper[k].x * st + r.upper[k].y * ct);
          }
          std::set<std::size_t> wide;
          for (auto & [row, v] : ring_v) {
            const double width = v.size() >= 10 ?
              stepBlockPercentile(v, 0.95) - stepBlockPercentile(v, 0.05) :
              *std::max_element(v.begin(), v.end()) - *std::min_element(v.begin(), v.end());
            if (width > p.upper_ring_width_max) {wide.insert(row);}
          }
          if (!wide.empty()) {
            Cloud kept;
            for (std::size_t k = 0; k < r.upper.size(); ++k) {
              if (wide.count(roi[upper_j[k]] / cloud.width)) {r.roi_band[upper_j[k]] = 0;} else {kept.push_back(r.upper[k]);}
            }
            r.upper = kept;
          }
        }
        r.lower_count = r.lower.size(); r.upper_count = r.upper.size();
      };
    if (structure) {
      auto estimate_zbase = [&]() {
          r.zbase = estimateStepBlockZbase(above_z, above_v, candidate.ztop - p.tape_overlap, candidate.zbot - p.tape_overlap,
            ring_gap, p.low_h, p.up_h,
            &r.zbase_span, &r.step_found, &r.zbase_coarse, &above_d, &above_row, &r.split_z, p.ring_narrow_ratio, p.ring_stray_gap);
          r.zbase_coarse = true;  // No pin has been established yet, even on a count rejection.
          split_bands();
        };
      estimate_zbase();
      // No step: with that background every ring over the lower box reads wide. Look again without it.
      if (const auto o = lower_outline(); !r.step_found && o.ok) {
        Cloud in;
        std::vector<uint8_t> in_edges;
        std::vector<double> in_z, in_v, in_d;
        std::vector<int> in_row;
        for (std::size_t k = 0; k < above_z.size(); ++k) {
          if (!o.has(above_v[k], above_d[k])) {continue;}
          in.push_back(above[k]); in_edges.push_back(above_edges[k]); in_z.push_back(above_z[k]);
          in_v.push_back(above_v[k]); in_d.push_back(above_d[k]); in_row.push_back(above_row[k]);
        }
        if (in_z.size() < above_z.size()) {
          above = in; above_edges = in_edges; above_z = in_z; above_v = in_v; above_d = in_d; above_row = in_row;
          estimate_zbase();
        }
      }
      if (zbase_lock && (r.lower_count < static_cast<std::size_t>(std::max(1, p.min_low_pts)) ||
        r.upper_count < static_cast<std::size_t>(std::max(1, p.min_up_pts)))) {
        r.zbase_from_lock = zbase_lock->value(Eigen::Vector2d(a.x, a.y), p, r.zbase);
        if (r.zbase_from_lock) {split_bands();}
      }
      r.verdict = "reject band counts";
    }
    timing.roi_us += elapsed(stage);
    if (structure && r.lower_count >= static_cast<std::size_t>(std::max(1, p.min_low_pts)) &&
      r.upper_count >= static_cast<std::size_t>(std::max(1, p.min_up_pts)))
    {
      stage = Clock::now();
      auto fit = fitStepBlock(r.lower, r.upper, Eigen::Vector2d(ct, st), p, prior, r.warm_started);
      r.zbase_pinned = p.zbase_pin_enable &&
        pinStepBlockZbase(above, above_z, above_v, ring_gap, fit, p, r.zbase, &above_edges, &above_row);
      r.zbase_coarse = !r.zbase_pinned;
      r.zbase_from_lock = false;
      if (!r.zbase_pinned && zbase_lock) {
        r.zbase_from_lock = zbase_lock->value(Eigen::Vector2d(a.x, a.y), p, r.zbase);
      }
      {
        split_bands(&fit);
        const auto cost = [&](const StepBlockFitVector & x) {
            return stepBlockSquareCost(r.lower, x[0], x[1], x[4], p.low_side, p.fit_cap) +
                   stepBlockSquareCost(r.upper, x[2], x[3], x[4], p.up_side, p.fit_cap);
          };
        fit = minimizeStepBlock(cost, fit.x);
      }
      std::vector<double> low_v, up_v;
      for (const auto & q : r.lower) {low_v.push_back(-q.x * st + q.y * ct);}
      for (const auto & q : r.upper) {up_v.push_back(-q.x * st + q.y * ct);}
      r.low_width = stepBlockPercentile(low_v, 0.95) - stepBlockPercentile(low_v, 0.05);
      // Sparse bands cannot afford to trim 10% of their silhouette samples.
      // Compare matching quantiles; changing only one band at 25 points
      // makes identical sparse silhouettes jump across the ratio gate.
      const double low_trim = low_v.size() >= 25 && up_v.size() >= 25 ? 0.10 : 0.05;
      const double up_trim = low_trim;
      const double low_ratio_width = stepBlockPercentile(low_v, 1 - low_trim) -
        stepBlockPercentile(low_v, low_trim);
      r.up_width = stepBlockPercentile(up_v, 1 - up_trim) -
        stepBlockPercentile(up_v, up_trim);
      // Both silhouettes lose up to one azimuth column to quantization.
      const double column_width = 2 * M_PI / cloud.width * range;
      r.width_ratio = low_ratio_width > 0.0 ?
        (r.up_width + column_width) / (low_ratio_width + column_width) : 0.0;
      r.cl = Eigen::Vector2d(fit.x[0], fit.x[1]);
      r.cu = Eigen::Vector2d(fit.x[2], fit.x[3]);
      r.yaw = std::fmod(std::fmod(fit.x[4], M_PI_2) + M_PI_2, M_PI_2);
      r.base_center = Eigen::Vector3d(r.cl.x(), r.cl.y(), r.zbase - 0.05);
      r.rms = r.lower_count + r.upper_count > 0 ?
        std::sqrt(fit.cost / (r.lower_count + r.upper_count)) : std::numeric_limits<double>::infinity();
      const Eigen::Vector2d d = r.cu - r.cl;
      r.offset = d.norm();
      const double angle = std::atan2(d.y(), d.x()) - r.yaw;
      const int axis = static_cast<int>(std::round(angle / M_PI_2));
      r.k = (axis % 4 + 4) % 4;
      r.margin_deg = std::abs(std::remainder(angle - axis * M_PI_2, 2 * M_PI)) * 180.0 / M_PI;
      bool label_ok = true;
      if (r.margin_deg > 45.0 - p.label_min_margin_deg) {
        if (prior) {r.k = prior->k; r.label_from_prior = true;} else {label_ok = false;}
      }
      double gap_heading = 0;
      if (p.tape_gap_refl_max > 0 && (r.gap_rows = stepBlockTapeGap(cloud, roi, p, r.cl, gap_heading)) > 0) {
        const double turn = std::remainder(gap_heading - r.yaw, 2 * M_PI);
        const int quarter = static_cast<int>(std::round(turn / M_PI_2));
        const double off = std::abs(turn - quarter * M_PI_2) * 180.0 / M_PI;
        if (off < 30.0) {   // the strip and the fitted square must describe the same block
          r.k = (quarter % 4 + 4) % 4; r.margin_deg = off;
          r.label_from_gap = true; r.label_from_prior = false; label_ok = true;
        }
      }
      if (p.tape_pitch_split > 0 && r.cl.norm() <= p.tape_pitch_max_range) {
        double widest = 0.0;
        r.tape_pitch = stepBlockTapePitch(cloud, roi, p, r.cl, r.tape_blocks, widest);
        // Strips wider apart than twice the split belong to neither agent. A band with no strip at
        // all across 75 mm is agent 1 with its strips blurred out: agent 2 never shows 60 mm without one.
        if (r.tape_pitch > 0) {
          r.agent_id = r.tape_pitch < p.tape_pitch_split ? 1 : r.tape_pitch < 2 * p.tape_pitch_split ? 2 : 0;
        } else if (widest >= 0.075) {   // one row is enough: a row along the top edge of the band mixes in the body
          r.agent_id = 1;
        }
      }
      r.yaw_h = std::remainder(r.yaw + r.k * M_PI_2, 2 * M_PI);
      const bool offset_ok = r.offset <= p.gate_offset_max && (r.label_from_gap || r.offset >= p.gate_offset_min);
      const bool counts_ok = r.lower_count >= static_cast<std::size_t>(std::max(1, p.min_low_pts)) &&
        r.upper_count >= static_cast<std::size_t>(std::max(1, p.min_up_pts));
      const bool low_width_ok = r.low_width >= p.gate_low_width_min && r.low_width <= p.gate_low_width_max;
      const bool ratio_ok = r.width_ratio >= p.gate_width_ratio_min && r.width_ratio <= p.gate_width_ratio_max;
      const bool step_ok = r.step_found || near_prior(candidate);
      const bool tape_ok = r.tape_count * (a.x * a.x + a.y * a.y) >= p.gate_tape_r2_min;
      r.valid = counts_ok && tape_ok && low_width_ok && ratio_ok && step_ok && label_ok &&
        r.rms <= p.max_fit_rms && offset_ok;
      r.verdict = !counts_ok ? "reject band counts" : !tape_ok ? "reject tape count" :
        !low_width_ok ? "reject lower width" :
        !ratio_ok ? "reject width ratio" : !step_ok ? "reject missing step" :
        !label_ok ? "reject ambiguous label" : r.rms > p.max_fit_rms ? "reject fit rms" :
        !offset_ok ? "reject offset" : "accepted";
      timing.fit_us += elapsed(stage);
    }
    char diagnostic[512];
    std::snprintf(diagnostic, sizeof(diagnostic),
      "candidate=%d %s low_width=%.4f width_ratio=%.3f step_found=%d rms=%.4f "
      "zbase=%.6f zbase_span=%.6f zbase_pinned=%d zbase_coarse=%d zbase_from_lock=%d low_count=%zu up_count=%zu up_width=%.6f offset_mm=%.1f margin_deg=%.1f gap_rows=%d "
      "tape_blocks=%d tape_pitch_mm=%.1f agent_id=%d",
      r.candidate_index, r.verdict.c_str(), r.low_width, r.width_ratio,
      static_cast<int>(r.step_found), r.rms, r.zbase, r.zbase_span, r.zbase_pinned,
      r.zbase_coarse, r.zbase_from_lock, r.lower_count, r.upper_count, r.up_width, r.offset * 1000.0, r.margin_deg,
      r.label_from_gap ? r.gap_rows : 0, r.tape_blocks, r.tape_pitch * 1000.0, r.agent_id);
    if (!candidate_verdicts.empty()) {candidate_verdicts += "; ";}
    candidate_verdicts += diagnostic;
    if (all) {all->push_back(r);}
    if (!tracks && r.valid && near_prior(candidate)) {
      best = std::move(r);
      break;
    }
    const bool better_fit = std::abs(r.rms - best.rms) < 0.001 ?
      r.above_count > best.above_count : r.rms < best.rms;
    if ((r.valid && !best.valid) || (r.valid && best.valid && better_fit) ||
      (!r.valid && !best.valid && (best.candidate_index < 0 || r.above_count > best.above_count)))
    {best = std::move(r);}
  }
  if (single_lock) {single_lock->observe(best, p);}
  if (std::getenv("STEP_BLOCK_COARSE_DUMP")) {std::fprintf(stderr, "VERDICTS %s\n", candidate_verdicts.c_str());}
  best.candidate_verdicts = std::move(candidate_verdicts);
  best.evaluated_candidates = evaluated;
  timing.total_us = elapsed(start);
  best.timings = timing;
  return best;
}

inline StepBlockResult detectStepBlock(
  const OrganizedCloud & cloud, const StepBlockParams & p = StepBlockParams{},
  const StepBlockResult * prior = nullptr, StepBlockZbaseLock * zbase_lock = nullptr)
{
  return detectStepBlockImpl(cloud, p, prior, zbase_lock, nullptr, nullptr);
}

// Every tape candidate in the cloud, evaluated (valid or not). r.track_index says which entry of
// `tracks` the candidate belongs to. *summary gets the single best candidate with the timings and
// per-candidate verdict text, as detectStepBlock would report them.
inline std::vector<StepBlockResult> detectStepBlocks(
  const OrganizedCloud & cloud, const StepBlockParams & p,
  const std::vector<StepBlockTrackRef> & tracks, StepBlockResult * summary = nullptr)
{
  std::vector<StepBlockResult> all;
  auto best = detectStepBlockImpl(cloud, p, nullptr, nullptr, &tracks, &all);
  if (summary) {*summary = std::move(best);}
  return all;
}

}  // namespace ouster_cluster

#endif  // OUSTER_CLUSTER__STEP_BLOCK_DETECT_HPP_
