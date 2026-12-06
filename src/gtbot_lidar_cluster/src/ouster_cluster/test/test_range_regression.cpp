#include <gtest/gtest.h>
#include <set>

#include "ouster_cluster/bev_density.hpp"
#include "ouster_cluster/bev_lines.hpp"
#include "ouster_cluster/plane_detect.hpp"

namespace
{
using namespace ouster_cluster;

// Single-frame, unrefined geometry pipeline from ouster_cluster.launch.py.
// Temporal confirmation, reflectivity and grow are not part of this regression.
struct LaunchParams
{
  BevDensityParams density;
  BevLineParams line;
  BevPlateParams segment;
  PlateRecoverParams recover;
  PlateParams plate;

  explicit LaunchParams(bool adaptive)
  {
    density.cell_size = 0.02;
    density.min_density = 7.0;
    density.max_density = 0.0;
    density.z_bin = 0.05;
    density.min_pts_per_bin = 2;
    density.min_z_bins = 2;
    density.dual_grid = true;
    density.drop_lonely = true;
    density.min_pts_per_bin_relax_range = adaptive ? 1.5 : 0.0;
    density.min_pts_per_bin_far = 1;
    line.cell_size = 0.02;
    line.min_cells = 5;
    line.max_width = 0.09;
    line.min_length = 0.05;
    line.max_length = 0.25;
    line.z_gap = 0.10;
    line.cell_run_gap = adaptive ? 0.06 : 0.0;
    line.cell_run_gap_per_m = 0.0488;
    line.cell_run_max_range = adaptive ? 1.6 : 0.0;
    line.diag_flank_gate = true;
    line.touch_connect = true;
    line.touch_gap = 0.015;
    line.touch_gap_per_m = 0.018;
    line.touch_xy_gap = 0.03;
    line.touch_xy_gap_near = adaptive ? 0.02 : 0.0;
    line.touch_xy_gap_near_range = adaptive ? 1.6 : 0.0;
    line.touch_min_matched = 4;
    line.touch_min_matched_relax_range = adaptive ? 1.5 : 0.0;
    line.touch_min_matched_far = 2;
    line.touch_min_ratio = 0.6;
    line.z_med_gap = 0.04;
    line.top_tol = 0.12;
    line.top_step = 0.0;
    line.max_segments = 50;
    segment.width = 0.14;
    segment.height = 0.10;
    segment.tol_width = 0.05;
    segment.tol_height = 0.04;
    segment.thickness_max = 0.0;
    recover.xy_half = 0.12;
    recover.z_margin_below = 0.0;
    recover.z_margin_above = 0.02;
    recover.tolerance = 0.02;
    recover.tolerance_start_range = 1.2;
    recover.tolerance_per_m = adaptive ? 0.01875 : 0.0;
    recover.tolerance_max = 0.05;
    recover.min_points = 10;
    recover.maha_threshold = 7.815;
    plate.thickness_max = 0.03;
    plate.width = 0.14;
    plate.height = 0.10;
    plate.size_tol = 0.03;
    plate.plane_trim_k = adaptive ? 3.0 : 0.0;
    plate.width_trim_pct = adaptive ? 0.03 : 0.0;
    plate.headroom_ratio = adaptive ? 0.25 : 0.0;
    plate.min_points = 10;
    segment.height_ring_comp_range = recover.height_ring_comp_range =
      plate.height_ring_comp_range = adaptive ? 2.0 : 0.0;
    segment.height_ring_comp_per_m = recover.height_ring_comp_per_m =
      plate.height_ring_comp_per_m = 0.0122;
    plate.height_ring_comp_min_rings = adaptive ? 2.5 : 0.0;
  }
};

Cloud::Ptr samplePlate(double range, double ring_phase = 0.0)
{
  auto cloud = Cloud::Ptr(new Cloud());
  // Face-on 14 x 10 cm plate, bottom at -0.39 m. Sample only rays falling
  // inside it; do not append edges or interpolate extra points between rings.
  const double dy = 0.0061 * range;
  const double dz = 0.0122 * range;
  for (int row = 0; ring_phase + row * dz <= 0.10; ++row) {
    for (int col = 0; col * dy <= 0.14; ++col) {
      pcl::PointXYZI pt;
      pt.x = static_cast<float>(range);
      pt.y = static_cast<float>(-0.07 + col * dy);
      pt.z = static_cast<float>(-0.39 + ring_phase + row * dz);
      pt.intensity = 100.0f;
      cloud->push_back(pt);
    }
  }
  return cloud;
}

struct Result
{
  bool green = false;
  bool recovered = false;
  bool is_plate = false;
};

Result detect(const Cloud::Ptr & raw, const LaunchParams & p)
{
  Result result;
  auto density = computeBevDensity(raw, p.density);
  for (const auto & s : extractBevLineSegments(density, p.line)) {
    if (!isPlateSegment(s, p.segment)) {continue;}
    result.green = true;
    auto recovered = recoverPlateCluster(
      density, (s.x0 + s.x1) * 0.5, (s.y0 + s.y1) * 0.5,
      s.z_min, s.z_max, p.recover);
    if (recovered->empty()) {continue;}
    result.recovered = true;
    pcl::PointIndices indices;
    for (std::size_t i = 0; i < recovered->size(); ++i) {
      indices.indices.push_back(static_cast<int>(i));
    }
    const auto inl = plateInliers(*recovered, indices, p.plate);
    const auto fit = fitRectangularPlate(*recovered, inl, p.plate);
    if (!fit.is_plate) {continue;}
    if (p.plate.headroom_ratio > 0.0 && plateBlockedAbove(
        plateHeadroomCount(*raw, fit, p.plate), inl.indices.size(), p.plate))
    {
      continue;
    }
    result.is_plate = true;
  }
  return result;
}

TEST(RangeRegression, BothSettingsDetectNearOS0Plates)
{
  for (double range : {1.14, 1.42}) {
    for (bool adaptive : {false, true}) {
      SCOPED_TRACE(::testing::Message() << "range=" << range << " adaptive=" << adaptive);
      const auto result = detect(samplePlate(range), LaunchParams(adaptive));
      EXPECT_TRUE(result.green);
      EXPECT_TRUE(result.recovered);
      EXPECT_TRUE(result.is_plate);
    }
  }
}

TEST(RangeRegression, AdaptiveDetectsTwoMetreOS0PlateWhileOldSettingsFail)
{
  auto cloud = samplePlate(2.0);
  const auto adaptive = detect(cloud, LaunchParams(true));
  EXPECT_TRUE(adaptive.green);
  EXPECT_TRUE(adaptive.recovered);
  EXPECT_TRUE(adaptive.is_plate);
  const auto old = detect(cloud, LaunchParams(false));
  EXPECT_TRUE(old.green);
  EXPECT_TRUE(old.recovered);
  EXPECT_FALSE(old.is_plate);
}

TEST(RangeRegression, AdaptiveDetects2p4mOS0Plate)
{
  auto cloud = samplePlate(2.4);
  const auto adaptive = detect(cloud, LaunchParams(true));
  EXPECT_TRUE(adaptive.green);
  EXPECT_TRUE(adaptive.recovered);
  EXPECT_TRUE(adaptive.is_plate);
  // The ideal sampler supplies four aligned rings per cell, so matched=4
  // still forms a segment; it does not reproduce the live sparse-cell loss.
  const auto old = detect(cloud, LaunchParams(false));
  EXPECT_TRUE(old.green);
}

TEST(RangeRegression, RingCompensationDetects2p3mThreeRingPlateOldFailsGreen)
{
  // Shift the ray phase by 2 cm: only three OS0 rings hit the 10 cm plate.
  const auto cloud = samplePlate(2.3, 0.02);
  std::set<float> rows;
  for (const auto & pt : cloud->points) {rows.insert(pt.z);}
  ASSERT_EQ(rows.size(), 3u);
  EXPECT_NEAR(*rows.rbegin() - *rows.begin(), 2.0 * 0.0122 * 2.3, 1e-7);
  LaunchParams params(true);
  // Policy since 2026-09-22 (plate.height_ring_comp_min_rings 2.5): the fit lifts a
  // far cluster only when its RAW z extent spans >= 2.5 ring spacings. An
  // ISOLATED 3-ring plate spans 2.0 and is therefore NOT accepted any more — the
  // same signature as a 2-ring sliver (pole base at 2.29 m) that was tracked
  // 141/150 frames. On the recorded 2.3-2.5 m scenes the plate stands on a box
  // and recover's widened crop admits the coplanar 4th ring (54/56 frames span
  // 3.0), so those scenes keep box 1.00; the loss is the free-standing case.
  const auto adaptive = detect(cloud, params);
  EXPECT_TRUE(adaptive.green);
  EXPECT_TRUE(adaptive.recovered);
  EXPECT_FALSE(adaptive.is_plate);
  params.plate.height_ring_comp_min_rings = 0.0;   // previous policy: always lift
  EXPECT_TRUE(detect(cloud, params).is_plate);
  // With a coplanar support row one ring spacing below the plate (box front
  // face flush with the plate), the widened recover crop admits it and the
  // cluster spans 3.0 spacings -> accepted under the new policy.
  auto supported = Cloud::Ptr(new Cloud(*cloud));
  {
    const float dz = static_cast<float>(0.0122 * 2.3);
    float zmin = 1e9f;
    for (const auto & pt : cloud->points) {zmin = std::min(zmin, pt.z);}
    for (const auto & pt : cloud->points) {
      if (pt.z == zmin) {pcl::PointXYZI q = pt; q.z = zmin - dz; supported->push_back(q);}
    }
  }
  params.plate.height_ring_comp_min_rings = 2.5;
  const auto with_support = detect(supported, params);
  EXPECT_TRUE(with_support.green);
  EXPECT_TRUE(with_support.is_plate);
  const auto old = detect(cloud, LaunchParams(false));
  EXPECT_FALSE(old.green);
  EXPECT_FALSE(old.recovered);
  EXPECT_FALSE(old.is_plate);

  // Isolate the height gate from OLD's density/connectivity settings.
  auto no_comp = params;
  no_comp.segment.height_ring_comp_range = no_comp.recover.height_ring_comp_range =
    no_comp.plate.height_ring_comp_range = 0.0;
  const auto density = computeBevDensity(cloud, no_comp.density);
  ASSERT_FALSE(extractBevLineSegments(density, no_comp.line).empty());
  EXPECT_FALSE(detect(cloud, no_comp).green);
}

TEST(RangeRegression, AdaptiveZBinRelaxationDecidesAt2p6m)
{
  auto cloud = samplePlate(2.6);
  const LaunchParams adaptive_params(true);
  const LaunchParams old_params(false);
  EXPECT_EQ(computeBevDensity(cloud, adaptive_params.density)->size(), 36u);
  EXPECT_TRUE(computeBevDensity(cloud, old_params.density)->empty());
  const auto adaptive = detect(cloud, adaptive_params);
  EXPECT_TRUE(adaptive.green);
  EXPECT_TRUE(adaptive.recovered);
  EXPECT_TRUE(adaptive.is_plate);
  const auto old = detect(cloud, old_params);
  EXPECT_FALSE(old.green);
}
}  // namespace

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
