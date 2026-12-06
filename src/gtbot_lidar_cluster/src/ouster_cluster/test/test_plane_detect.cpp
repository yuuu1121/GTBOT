#include <gtest/gtest.h>
#include <cmath>

#include "ouster_cluster/plane_detect.hpp"

using ouster_cluster::Cloud;
using ouster_cluster::PlateParams;
using ouster_cluster::fitRectangularPlate;
using ouster_cluster::PreprocessParams;
using ouster_cluster::preprocessCloud;
using ouster_cluster::clusterEuclideanGrid;

namespace
{
// Small grid blob around (cx, cy, cz): nx x ny points spaced `step`.
void addBlob(Cloud & c, float cx, float cy, float cz, int nx, int ny, float step)
{
  for (int i = 0; i < nx; ++i) {
    for (int j = 0; j < ny; ++j) {
      pcl::PointXYZI p;
      p.x = cx + i * step;
      p.y = cy + j * step;
      p.z = cz;
      p.intensity = 100.0f;
      c.push_back(p);
    }
  }
}
}  // namespace

// Two blobs 1m apart with tolerance 0.05 -> exactly two clusters.
TEST(GridCluster, SeparatesTwoBlobs)
{
  Cloud c;
  addBlob(c, 0.0f, 0.0f, 0.0f, 5, 4, 0.02f);   // 20 pts
  addBlob(c, 1.0f, 0.0f, 0.0f, 5, 4, 0.02f);   // 20 pts
  auto clusters = clusterEuclideanGrid(c, 0.05, 5);
  ASSERT_EQ(clusters.size(), 2u);
  EXPECT_EQ(clusters[0].indices.size(), 20u);
  EXPECT_EQ(clusters[1].indices.size(), 20u);
}

// A chain of points each 0.9 x tolerance apart connects transitively into ONE
// cluster (euclidean clustering semantics, same as PCL EC).
TEST(GridCluster, ChainConnectsTransitively)
{
  Cloud c;
  for (int i = 0; i < 10; ++i) {
    pcl::PointXYZI p;
    p.x = i * 0.027f;  // 0.9 x tol
    p.y = 0.0f; p.z = 0.0f; p.intensity = 100.0f;
    c.push_back(p);
  }
  auto clusters = clusterEuclideanGrid(c, 0.03, 10);
  ASSERT_EQ(clusters.size(), 1u);
  EXPECT_EQ(clusters[0].indices.size(), 10u);
}

// Clusters below min_points are dropped; empty input yields no clusters.
TEST(GridCluster, MinPointsDropsSmallCluster)
{
  Cloud c;
  addBlob(c, 0.0f, 0.0f, 0.0f, 2, 2, 0.01f);  // 4 pts < min 5
  auto clusters = clusterEuclideanGrid(c, 0.05, 5);
  EXPECT_TRUE(clusters.empty());
  Cloud empty;
  EXPECT_TRUE(clusterEuclideanGrid(empty, 0.05, 5).empty());
}

// Two points in DIAGONAL hash cells but within tolerance still connect
// (the neighbour sweep must cover the full 27-cell cube, not just faces).
TEST(GridCluster, DiagonalCellNeighborConnects)
{
  Cloud c;
  pcl::PointXYZI a, b;
  a.x = 0.028f; a.y = 0.028f; a.z = 0.0f; a.intensity = 100.0f;  // cell (0,0,0)
  b.x = 0.031f; b.y = 0.031f; b.z = 0.0f; b.intensity = 100.0f;  // cell (1,1,0)
  c.push_back(a); c.push_back(b);
  auto clusters = clusterEuclideanGrid(c, 0.03, 2);
  ASSERT_EQ(clusters.size(), 1u);
  EXPECT_EQ(clusters[0].indices.size(), 2u);
}

namespace
{
// Add a filled rectangle of points on a plane. `origin` is a corner; `u`,`v`
// span the rectangle; steps control density.
void addRect(Cloud & c, const Eigen::Vector3f & origin,
  const Eigen::Vector3f & u, const Eigen::Vector3f & v, int nu, int nv)
{
  for (int i = 0; i <= nu; ++i) {
    for (int j = 0; j <= nv; ++j) {
      const float a = static_cast<float>(i) / nu, b = static_cast<float>(j) / nv;
      Eigen::Vector3f p = origin + a * u + b * v;
      pcl::PointXYZI pt; pt.x = p.x(); pt.y = p.y(); pt.z = p.z(); pt.intensity = 0;
      c.push_back(pt);
    }
  }
}
}  // namespace

// Helper: make a PointIndices covering all points of a cloud.
static pcl::PointIndices allIdx(const Cloud & c)
{
  pcl::PointIndices idx;
  for (int i = 0; i < static_cast<int>(c.size()); ++i) {idx.indices.push_back(i);}
  return idx;
}

TEST(PlateHeadroom, FreeStandingPlateHasNothingAbove)
{
  Cloud c;
  addRect(c, {1.0f, -0.07f, -0.10f}, {0, 0.14f, 0}, {0, 0, 0.10f}, 9, 9);
  PlateParams p;
  p.headroom_ratio = 0.25;
  const auto fit = fitRectangularPlate(c, allIdx(c), p);
  ASSERT_TRUE(fit.is_plate);
  const int count = ouster_cluster::plateHeadroomCount(c, fit, p);
  EXPECT_EQ(count, 0);
  EXPECT_FALSE(ouster_cluster::plateBlockedAbove(count, c.size(), p));
}

TEST(PlateHeadroom, CroppedTallSurfaceIsBlocked)
{
  Cloud c;
  addRect(c, {1.0f, -0.07f, -0.10f}, {0, 0.14f, 0}, {0, 0, 0.10f}, 9, 9);
  PlateParams p;
  p.headroom_ratio = 0.25;
  const auto fit = fitRectangularPlate(c, allIdx(c), p);
  ASSERT_TRUE(fit.is_plate);
  const auto inliers = c.size();
  // Continue with the same horizontal and vertical sampling, 40 cm above.
  addRect(c, {1.0f, -0.07f, 0.0f}, {0, 0.14f, 0}, {0, 0, 0.40f}, 9, 36);
  const int count = ouster_cluster::plateHeadroomCount(c, fit, p);
  EXPECT_EQ(count, 90);
  EXPECT_TRUE(ouster_cluster::plateBlockedAbove(count, inliers, p));
}

TEST(PlateHeadroom, RangeScaledGapSkipsMissedTopRing)
{
  Cloud c;
  addRect(c, {1.9f, -0.07f, -0.10f}, {0, 0.14f, 0}, {0, 0, 0.10f}, 9, 9);
  PlateParams p;
  p.headroom_ratio = 0.25;
  const auto fit = fitRectangularPlate(c, allIdx(c), p);
  ASSERT_TRUE(fit.is_plate);
  // Lower the fixed gap to prove the range-scaled term excludes the ring.
  p.headroom_gap = 0.02;
  addBlob(c, 1.9f, -0.07f, 0.023f, 1, 10, 0.014f);
  EXPECT_EQ(ouster_cluster::plateHeadroomCount(c, fit, p), 0);
  p.headroom_gap_per_m = 0.0;
  EXPECT_EQ(ouster_cluster::plateHeadroomCount(c, fit, p), 10);
}

TEST(PlateHeadroom, TwoStrayPointsDoNotBlock)
{
  Cloud c;
  addRect(c, {1.0f, -0.07f, -0.10f}, {0, 0.14f, 0}, {0, 0, 0.10f}, 9, 9);
  PlateParams p;
  p.headroom_ratio = 0.25;
  const auto fit = fitRectangularPlate(c, allIdx(c), p);
  ASSERT_TRUE(fit.is_plate);
  const auto inliers = c.size();
  ASSERT_EQ(inliers, 100u);
  addBlob(c, 1.0f, 0.0f, 0.08f, 1, 2, 0.01f);
  const int count = ouster_cluster::plateHeadroomCount(c, fit, p);
  EXPECT_EQ(count, 2);
  EXPECT_FALSE(ouster_cluster::plateBlockedAbove(count, inliers, p));
  // Isolate the absolute floor, then the ratio's rounded-up boundary.
  p.headroom_ratio = 0.01;
  EXPECT_FALSE(ouster_cluster::plateBlockedAbove(4, inliers, p));
  EXPECT_TRUE(ouster_cluster::plateBlockedAbove(5, inliers, p));
  p.headroom_ratio = 0.25;
  EXPECT_FALSE(ouster_cluster::plateBlockedAbove(25, 101, p));
  EXPECT_TRUE(ouster_cluster::plateBlockedAbove(26, 101, p));
}

TEST(PlateHeadroom, ZeroRatioNeverBlocks)
{
  PlateParams p;
  EXPECT_DOUBLE_EQ(p.headroom_ratio, 0.0);
  EXPECT_FALSE(ouster_cluster::plateBlockedAbove(1000, 100, p));
  EXPECT_FALSE(ouster_cluster::plateBlockedAbove(1000, 0, p));
}

TEST(PlateFit, WidthTrimRejectsOnPlaneSideOutliers)
{
  Cloud c;
  addRect(c, {1.4f, -0.07f, 0.0f}, {0, 0.14f, 0}, {0, 0, 0.10f}, 13, 9);
  for (float y : {0.10f, 0.11f}) {
    pcl::PointXYZI pt;
    pt.x = 1.4f; pt.y = y; pt.z = 0.05f; pt.intensity = 0;
    c.push_back(pt);
  }
  PlateParams p;
  const auto off = fitRectangularPlate(c, allIdx(c), p);
  EXPECT_FALSE(off.is_plate);
  EXPECT_GT(off.bev_width, 0.17);
  p.width_trim_pct = 0.03;
  const auto on = fitRectangularPlate(c, allIdx(c), p);
  EXPECT_TRUE(on.is_plate);
  EXPECT_NEAR(on.bev_width, 0.14, 0.03);
  EXPECT_EQ(on.thickness, off.thickness);
  EXPECT_EQ(on.height, off.height);
  EXPECT_EQ(on.yaw, off.yaw);
  EXPECT_EQ(on.center_xy, off.center_xy);
  EXPECT_EQ(on.z_min, off.z_min);
  EXPECT_EQ(on.z_max, off.z_max);
}

TEST(PlateFit, WidthTrimStillRejectsUniformlyWidePlate)
{
  Cloud c;
  addRect(c, {1.4f, -0.10f, 0.0f}, {0, 0.20f, 0}, {0, 0, 0.10f}, 13, 9);
  PlateParams p;
  p.width_trim_pct = 0.03;
  const auto fit = fitRectangularPlate(c, allIdx(c), p);
  EXPECT_FALSE(fit.is_plate);
  EXPECT_GT(fit.bev_width, 0.17);
}

TEST(PlateFit, WidthTrimDisabledPreservesCleanPlate)
{
  Cloud c;
  addRect(c, {1.4f, -0.07f, 0.0f}, {0, 0.14f, 0}, {0, 0, 0.10f}, 13, 9);
  PlateParams p;
  EXPECT_EQ(p.width_trim_pct, 0.0);
  const auto baseline = fitRectangularPlate(c, allIdx(c), p);
  // Face-on clean plate: legacy max-min equals the exact stored y extent.
  EXPECT_EQ(baseline.bev_width, double(c.back().y) - double(c.front().y));
  p.width_trim_pct = 0.0;
  const auto off = fitRectangularPlate(c, allIdx(c), p);
  EXPECT_TRUE(off.is_plate);
  EXPECT_EQ(off.is_plate, baseline.is_plate);
  EXPECT_EQ(off.bev_width, baseline.bev_width);
  EXPECT_EQ(off.thickness, baseline.thickness);
  EXPECT_EQ(off.height, baseline.height);
  EXPECT_EQ(off.yaw, baseline.yaw);
  EXPECT_EQ(off.center_xy, baseline.center_xy);
  EXPECT_EQ(off.z_min, baseline.z_min);
  EXPECT_EQ(off.z_max, baseline.z_max);
}

TEST(PlateInliers, DisabledPreservesInputIndices)
{
  Cloud c;
  addRect(c, {1.0f, -0.07f, 0.0f}, {0, 0.14f, 0}, {0, 0, 0.10f}, 15, 5);
  auto idx = allIdx(c);
  std::reverse(idx.indices.begin(), idx.indices.end());
  PlateParams p;
  EXPECT_EQ(p.plane_trim_k, 0.0);
  EXPECT_EQ(ouster_cluster::plateInliers(c, idx, p).indices, idx.indices);
}

TEST(PlateInliers, FloorKeepsNoiseFreePlate)
{
  Cloud c;
  addRect(c, {1.4f, -0.07f, 0.0f}, {0, 0.14f, 0}, {0, 0, 0.10f}, 15, 5);
  PlateParams p;
  p.plane_trim_k = 3.0;
  const auto idx = allIdx(c);
  EXPECT_EQ(ouster_cluster::plateInliers(c, idx, p).indices, idx.indices);
}

TEST(PlateInliers, RemovesSeatAndSideContaminantsBeforeFit)
{
  Cloud c;
  addRect(c, {1.4f, -0.07f, 0.0f}, {0, 0.14f, 0}, {0, 0, 0.10f}, 15, 5);
  for (std::size_t i = 0; i < c.size(); ++i) {
    c.points[i].x += (static_cast<int>(i % 5) - 2) * 0.002f;
  }
  const auto plate = allIdx(c);  // six ring rows x sixteen points
  for (int i = 0; i < 12; ++i) {
    pcl::PointXYZI pt;
    pt.x = 1.4f - (0.03f + 0.03f * i / 11);
    pt.y = -0.07f + 0.14f * i / 11;
    pt.z = 0.0f;
    pt.intensity = 0.0f;
    c.push_back(pt);
  }
  for (int i = 0; i < 4; ++i) {
    pcl::PointXYZI pt;
    pt.x = 1.38f; pt.y = 0.09f; pt.z = 0.02f + i * 0.02f; pt.intensity = 0.0f;
    c.push_back(pt);
  }
  PlateParams p;
  p.plane_trim_k = 3.0;
  const auto all = fitRectangularPlate(c, allIdx(c), p);
  EXPECT_FALSE(all.is_plate);
  EXPECT_GT(all.thickness, 0.03);
  const auto inl = ouster_cluster::plateInliers(c, allIdx(c), p);
  EXPECT_EQ(inl.indices, plate.indices);
  const auto fit = fitRectangularPlate(c, inl, p);
  EXPECT_TRUE(fit.is_plate);
  EXPECT_NEAR(fit.bev_width, 0.14, 0.03);
}

TEST(PlateInliers, UniformThickObjectStillRejected)
{
  Cloud c;
  for (int i = 0; i <= 6; ++i) {
    addRect(c, {1.4f + i * 0.01f, -0.07f, 0.0f},
      {0, 0.14f, 0}, {0, 0, 0.10f}, 15, 5);
  }
  PlateParams p;
  p.plane_trim_k = 3.0;
  const auto idx = allIdx(c);
  const auto inl = ouster_cluster::plateInliers(c, idx, p);
  EXPECT_EQ(inl.indices, idx.indices);
  const auto fit = fitRectangularPlate(c, inl, p);
  EXPECT_FALSE(fit.is_plate);
  EXPECT_GT(fit.thickness, 0.03);
}

TEST(PlateInliers, TooFewInliersReturnsPreviousSet)
{
  Cloud c;
  addRect(c, {1.4f, -0.07f, 0.0f}, {0, 0.14f, 0}, {0, 0, 0.10f}, 2, 2);
  pcl::PointXYZI pt;
  pt.x = 1.5f; pt.y = 0.0f; pt.z = 0.05f; pt.intensity = 0.0f;
  c.push_back(pt);
  PlateParams p;
  p.plane_trim_k = 3.0;
  const auto idx = allIdx(c);
  EXPECT_EQ(ouster_cluster::plateInliers(c, idx, p).indices, idx.indices);
  // Prove trimming would actually drop below the default minimum of ten.
  p.min_points = 3;
  EXPECT_EQ(ouster_cluster::plateInliers(c, idx, p).indices.size(), 9u);
  p.min_points = 11;
  EXPECT_EQ(ouster_cluster::plateInliers(c, idx, p).indices, idx.indices);
}

// A 14cm-wide (y), 10cm-tall (z), thin (x~0) upright plate at x=1 -> is_plate.
TEST(PlaneDetect, AcceptsTargetPlate)
{
  Cloud c;
  addRect(c, {1.0f, -0.07f, 0.0f}, {0, 0.14f, 0}, {0, 0, 0.10f}, 14, 10);
  PlateParams p;
  auto f = fitRectangularPlate(c, allIdx(c), p);
  EXPECT_TRUE(f.is_plate);
  EXPECT_NEAR(f.bev_width, 0.14, 0.03);
  EXPECT_NEAR(f.height, 0.10, 0.03);
  EXPECT_LT(f.thickness, 0.03);
}

TEST(PlaneDetect, RingHeightCompensationKeepsRawHeight)
{
  for (float range : {1.0f, 2.0f, 2.3f}) {
    SCOPED_TRACE(range);
    Cloud c;
    addRect(c, {range, -0.07f, 0.0f}, {0, 0.14f, 0}, {0, 0, 0.056f}, 14, 2);
    PlateParams p;
    const auto off = fitRectangularPlate(c, allIdx(c), p);
    EXPECT_FALSE(off.is_plate);
    p.height_ring_comp_range = 2.0;
    const auto on = fitRectangularPlate(c, allIdx(c), p);
    EXPECT_EQ(on.is_plate, range > 2.0f);
    EXPECT_NEAR(on.height, 0.056, 1e-7);
    EXPECT_EQ(on.height, off.height);
    EXPECT_EQ(on.bev_width, off.bev_width);
    EXPECT_EQ(on.thickness, off.thickness);
  }
}

// Fit-level twin of the segment test: at 2.3 m a 3-ring plate (raw 0.084) is
// lifted, a 2-ring sliver (raw 0.059) is not once min_rings is set.
TEST(PlaneDetect, RingHeightCompensationRequiresMinimumRings)
{
  const float r = 2.3f, ring = 0.0122f * r;
  Cloud plate, sliver;
  addRect(plate, {r, -0.07f, 0.0f}, {0, 0.14f, 0}, {0, 0, 3.0f * ring}, 14, 4);
  addRect(sliver, {r, -0.07f, 0.0f}, {0, 0.14f, 0}, {0, 0, 2.1f * ring}, 14, 3);
  PlateParams p;
  p.height_ring_comp_range = 2.0;
  EXPECT_TRUE(fitRectangularPlate(plate, allIdx(plate), p).is_plate);
  EXPECT_TRUE(fitRectangularPlate(sliver, allIdx(sliver), p).is_plate);
  p.height_ring_comp_min_rings = 2.5;
  EXPECT_TRUE(fitRectangularPlate(plate, allIdx(plate), p).is_plate);
  EXPECT_FALSE(fitRectangularPlate(sliver, allIdx(sliver), p).is_plate);
}

// Too wide in BEV (30cm) -> rejected.
TEST(PlaneDetect, RejectsWidePlate)
{
  Cloud c;
  addRect(c, {1.0f, -0.15f, 0.0f}, {0, 0.30f, 0}, {0, 0, 0.10f}, 30, 10);
  PlateParams p;
  EXPECT_FALSE(fitRectangularPlate(c, allIdx(c), p).is_plate);
}

// Too tall (30cm) -> rejected.
TEST(PlaneDetect, RejectsTallPlate)
{
  Cloud c;
  addRect(c, {1.0f, -0.07f, 0.0f}, {0, 0.14f, 0}, {0, 0, 0.30f}, 14, 30);
  PlateParams p;
  EXPECT_FALSE(fitRectangularPlate(c, allIdx(c), p).is_plate);
}

// Thick box (10cm in x) -> not a plane, rejected.
TEST(PlaneDetect, RejectsThickBox)
{
  Cloud c;
  // volume: x in [1,1.1], y 14cm, z 10cm
  for (int i = 0; i <= 5; ++i) {
    addRect(c, {1.0f + 0.02f * i, -0.07f, 0.0f}, {0, 0.14f, 0}, {0, 0, 0.10f}, 14, 10);
  }
  PlateParams p;
  EXPECT_FALSE(fitRectangularPlate(c, allIdx(c), p).is_plate);
}

// Lying flat on the ground (z ~ 0 range) -> height fails, rejected.
TEST(PlaneDetect, RejectsFlatPlate)
{
  Cloud c;
  // horizontal 14x10 plate at z=0: x spans 0.14, y spans 0.10, z~0
  addRect(c, {1.0f, -0.05f, 0.0f}, {0.14f, 0, 0}, {0, 0.10f, 0}, 14, 10);
  PlateParams p;
  EXPECT_FALSE(fitRectangularPlate(c, allIdx(c), p).is_plate);
}

// preprocessCloud: the z-band crop drops points outside [z_min, z_max].
TEST(Preprocess, ZBandDropsFloorAndCeiling)
{
  auto c = Cloud::Ptr(new Cloud());
  c->push_back(pcl::PointXYZI());               // floor point, z far below
  c->back().x = 1.0f; c->back().y = 0.0f; c->back().z = -2.0f;
  c->push_back(pcl::PointXYZI());               // keeper, z inside band
  c->back().x = 1.0f; c->back().y = 0.0f; c->back().z = -0.2f;
  c->push_back(pcl::PointXYZI());               // ceiling point, z far above
  c->back().x = 1.0f; c->back().y = 0.0f; c->back().z = 2.0f;

  PreprocessParams p;
  p.z_min = -1.0; p.z_max = 1.0; p.voxel_leaf = 0.0; p.max_range = 0.0;
  auto out = preprocessCloud(c, p);
  ASSERT_EQ(out->size(), 1u);
  EXPECT_NEAR(out->points[0].z, -0.2f, 1e-4);
}

// preprocessCloud: the range crop drops points beyond max_range.
TEST(Preprocess, RangeCropDropsFarPoints)
{
  auto c = Cloud::Ptr(new Cloud());
  c->push_back(pcl::PointXYZI());               // near
  c->back().x = 1.0f; c->back().y = 0.0f; c->back().z = 0.0f;
  c->push_back(pcl::PointXYZI());               // far (5m)
  c->back().x = 5.0f; c->back().y = 0.0f; c->back().z = 0.0f;

  PreprocessParams p;
  p.max_range = 3.0; p.z_min = -1.0; p.z_max = 1.0; p.voxel_leaf = 0.0;
  auto out = preprocessCloud(c, p);
  ASSERT_EQ(out->size(), 1u);
  EXPECT_NEAR(out->points[0].x, 1.0f, 1e-4);
}

// --- recoverPlateCluster: seed-grown final clustering ------------------------

// Seeded at the (possibly shortened) green segment's centre, the recovery
// clusters the RAW points in a crop box sized by the plate's physical size —
// so it returns the FULL plate even when the density gates shortened the
// segment. Points outside the crop never enter.
TEST(PlateRecover, RecoversFullPlateAndIgnoresFarNoise)
{
  auto cloud = Cloud::Ptr(new Cloud());
  // full plate: 0.14 along y at x=1.0, z 0.00..0.10, 1cm spacing
  addRect(*cloud, {1.0f, -0.07f, 0.0f}, {0, 0.14f, 0}, {0, 0, 0.10f}, 14, 10);
  const std::size_t plate_pts = cloud->size();
  // far clutter, outside the crop box
  addRect(*cloud, {2.0f, 2.0f, 0.0f}, {0, 0.1f, 0}, {0, 0, 0.1f}, 10, 10);

  ouster_cluster::PlateRecoverParams p;
  p.xy_half = 0.12;
  p.tolerance = 0.03;
  p.min_points = 10;
  // seed: as if the segment came out short — centre is right, z-band correct
  auto rec = ouster_cluster::recoverPlateCluster(cloud, 1.0, 0.0, 0.0, 0.10, p);
  EXPECT_EQ(rec->size(), plate_pts);  // full plate back, clutter out
}

// The z-crop is the floor guard: the plate floats at z 0.03..0.13 above a
// floor at z=0 that IS within clustering tolerance of the plate's bottom.
// With a tight lower margin the floor never enters the input; with a huge
// lower margin (control) the cluster bridges into the floor.
TEST(PlateRecover, ZCropKeepsFloorOut)
{
  auto cloud = Cloud::Ptr(new Cloud());
  addRect(*cloud, {1.0f, -0.07f, 0.03f}, {0, 0.14f, 0}, {0, 0, 0.10f}, 14, 10);
  const std::size_t plate_pts = cloud->size();
  // floor at z=0 covering the whole crop box, 1cm spacing
  addRect(*cloud, {0.85f, -0.15f, 0.0f}, {0.3f, 0, 0}, {0, 0.3f, 0}, 30, 30);

  ouster_cluster::PlateRecoverParams p;
  p.xy_half = 0.12;
  p.tolerance = 0.04;        // plate bottom (0.03) is within 0.04 of the floor
  p.min_points = 10;
  p.z_margin_below = 0.0;    // crop floor: z >= 0.03 -> floor (z=0) excluded
  auto rec = ouster_cluster::recoverPlateCluster(cloud, 1.0, 0.0, 0.03, 0.13, p);
  EXPECT_EQ(rec->size(), plate_pts);

  p.z_margin_below = 0.10;   // control: crop reaches the floor -> bridges
  auto bad = ouster_cluster::recoverPlateCluster(cloud, 1.0, 0.0, 0.03, 0.13, p);
  EXPECT_GT(bad->size(), plate_pts);
}

// Two disconnected clusters inside the crop: the plate at the seed and a
// DENSER blob near the crop edge. The recovery returns the cluster nearest
// the seed, not the bigger one.
TEST(PlateRecover, PicksSeedClusterNotTheBiggerOne)
{
  auto cloud = Cloud::Ptr(new Cloud());
  addRect(*cloud, {1.0f, -0.07f, 0.0f}, {0, 0.14f, 0}, {0, 0, 0.10f}, 14, 10);
  const std::size_t plate_pts = cloud->size();
  // denser blob: y 0.105..0.115 (gap 0.035 > tolerance), inside xy_half 0.12
  addRect(*cloud, {1.0f, 0.105f, 0.0f}, {0, 0.01f, 0}, {0, 0, 0.10f}, 4, 40);

  ouster_cluster::PlateRecoverParams p;
  p.xy_half = 0.12;
  p.tolerance = 0.03;
  p.min_points = 10;
  auto rec = ouster_cluster::recoverPlateCluster(cloud, 1.0, 0.0, 0.0, 0.10, p);
  EXPECT_EQ(rec->size(), plate_pts);
}

// Mahalanobis trim: stray points chained onto the plate within clustering
// tolerance (so euclidean keeps them in the SAME cluster) but sticking out in
// the thickness direction are off the cluster's shape -> trimmed. With the
// trim disabled (threshold 0) they stay.
TEST(PlateRecover, MahalanobisTrimsOffShapeStrays)
{
  auto cloud = Cloud::Ptr(new Cloud());
  // plate in the y-z plane at x=1.0 (thickness ~0)
  addRect(*cloud, {1.0f, -0.07f, 0.0f}, {0, 0.14f, 0}, {0, 0, 0.10f}, 14, 10);
  const std::size_t plate_pts = cloud->size();
  // stray chain off the plate face, 2cm spacing (within tolerance 0.03)
  for (float dx : {0.02f, 0.04f, 0.06f}) {
    pcl::PointXYZI pt; pt.x = 1.0f + dx; pt.y = 0.0f; pt.z = 0.05f; pt.intensity = 0;
    cloud->push_back(pt);
  }

  ouster_cluster::PlateRecoverParams p;
  p.xy_half = 0.12;
  p.tolerance = 0.03;
  p.min_points = 10;
  p.maha_threshold = 0.0;    // trim off: strays ride along
  auto raw = ouster_cluster::recoverPlateCluster(cloud, 1.0, 0.0, 0.0, 0.10, p);
  EXPECT_EQ(raw->size(), plate_pts + 3);

  p.maha_threshold = 7.815;  // chi^2 dof=3, 95%: off-shape strays trimmed
  auto trimmed = ouster_cluster::recoverPlateCluster(cloud, 1.0, 0.0, 0.0, 0.10, p);
  EXPECT_EQ(trimmed->size(), plate_pts);
}

// accumulateClouds concatenates a ring of frames into one cloud. Two frames
// whose scan rings are INTERLEAVED (5cm apart each, offset 2.5cm) are each too
// sparse to cluster at tolerance 0.03, but their union fills the gaps into one
// connected plate.
TEST(PlateRecover, AccumulatedFramesFillSparseRings)
{
  // a horizontal ring of 15 points along y at x=1.0, at height z
  auto addRing = [](Cloud & c, float z) {
      for (int i = 0; i <= 14; ++i) {
        pcl::PointXYZI p; p.x = 1.0f; p.y = -0.07f + 0.01f * i; p.z = z; p.intensity = 0;
        c.push_back(p);
      }
    };
  // frame A: rings at z 0, 0.05, 0.10 (5cm apart)
  auto a = Cloud::Ptr(new Cloud());
  for (float z : {0.00f, 0.05f, 0.10f}) {addRing(*a, z);}
  // frame B: interleaved rings at z 0.025, 0.075 (fills A's gaps)
  auto b = Cloud::Ptr(new Cloud());
  for (float z : {0.025f, 0.075f}) {addRing(*b, z);}

  ouster_cluster::PlateRecoverParams p;
  p.xy_half = 0.12;
  p.tolerance = 0.03;
  p.min_points = 10;
  p.maha_threshold = 0.0;  // isolate the accumulation effect

  // single frame A: rings 5cm apart > tolerance 0.03 -> split, no full plate
  auto single = ouster_cluster::recoverPlateCluster(a, 1.0, 0.0, 0.0, 0.10, p);
  EXPECT_LT(single->size(), a->size());  // could not connect all rings

  // accumulate A + B: interleaved -> gaps 2.5cm < tolerance -> one cluster
  auto acc = ouster_cluster::accumulateClouds({a, b});
  auto both = ouster_cluster::recoverPlateCluster(acc, 1.0, 0.0, 0.0, 0.10, p);
  EXPECT_EQ(both->size(), a->size() + b->size());  // whole plate recovered
}

// accumulateClouds on an empty list -> empty cloud, no crash.
TEST(PlateRecover, AccumulateEmptyList)
{
  auto out = ouster_cluster::accumulateClouds({});
  EXPECT_TRUE(out->empty());
}

// Too few points in the crop -> empty result, no crash.
TEST(PlateRecover, EmptyWhenTooFewPoints)
{
  auto cloud = Cloud::Ptr(new Cloud());
  addRect(*cloud, {1.0f, 0.0f, 0.0f}, {0, 0.02f, 0}, {0, 0, 0.02f}, 1, 1);  // 4 pts

  ouster_cluster::PlateRecoverParams p;
  p.min_points = 10;
  auto rec = ouster_cluster::recoverPlateCluster(cloud, 1.0, 0.0, 0.0, 0.10, p);
  EXPECT_TRUE(rec->empty());
}

// Opt-in grow stage. The recover core comes from the DENSITY map, which drops
// the plate's sparse rim cells, so the core is narrower than the plate.
// growPlateCluster adds back raw points that lie on the core's plane and touch
// the core. A bracket 2.5cm behind the plate is within clustering tolerance
// of the core (raw euclidean recover would have fused it) but off-plane, so
// it must stay out. Raw points coinciding with core points are not duplicated.
TEST(PlateRecover, GrowRestoresRimAndRejectsOffPlaneBracket)
{
  // full plate: 0.14 along y at x=1.0, z 0..0.10, 1cm spacing (15 x 11 pts)
  auto raw = Cloud::Ptr(new Cloud());
  addRect(*raw, {1.0f, -0.07f, 0.0f}, {0, 0.14f, 0}, {0, 0, 0.10f}, 14, 10);
  const std::size_t plate_pts = raw->size();
  // core: the same plate minus 2cm of rim per side (what the density gate kept)
  auto core = Cloud::Ptr(new Cloud());
  addRect(*core, {1.0f, -0.05f, 0.0f}, {0, 0.10f, 0}, {0, 0, 0.10f}, 10, 10);
  ASSERT_LT(core->size(), plate_pts);
  // bracket 2.5cm behind the plate: within 0.03 of core points, off-plane
  addRect(*raw, {1.025f, -0.02f, 0.02f}, {0, 0.04f, 0}, {0, 0, 0.06f}, 4, 6);

  ouster_cluster::PlateRecoverParams p;
  p.xy_half = 0.12;
  p.tolerance = 0.03;
  p.min_points = 10;
  auto grown = ouster_cluster::growPlateCluster(raw, core, 1.0, 0.0, 0.0, 0.10, 0.015, p);
  EXPECT_EQ(grown->size(), plate_pts);  // rim back, bracket out, no duplicates

  // control: a plane gate looser than the bracket offset lets it fuse in
  auto loose = ouster_cluster::growPlateCluster(raw, core, 1.0, 0.0, 0.0, 0.10, 0.05, p);
  EXPECT_GT(loose->size(), plate_pts);

  // off (dist <= 0) returns the core unchanged
  auto off = ouster_cluster::growPlateCluster(raw, core, 1.0, 0.0, 0.0, 0.10, 0.0, p);
  EXPECT_EQ(off->size(), core->size());
}

TEST(PlateRecover, RangeToleranceEffectiveValueTable)
{
  ouster_cluster::PlateRecoverParams p;
  p.tolerance = 0.02;
  p.tolerance_per_m = 0.01875;
  const double ranges[] = {1.0, 1.14, 1.42, 2.0, 3.0, 10.0};
  const double expected[] = {0.02, 0.02, 0.024125, 0.035, 0.05, 0.05};
  for (int i = 0; i < 6; ++i) {
    EXPECT_NEAR(ouster_cluster::plateRecoverTolerance(ranges[i], p), expected[i], 1e-12);
  }
  p.tolerance_max = 0.01;  // active cap must not reduce the base tolerance
  for (double r : {1.0, 3.0}) {
    EXPECT_EQ(ouster_cluster::plateRecoverTolerance(r, p), 0.02);
  }
  p.tolerance_per_m = 0.0;
  p.tolerance_max = 0.001;  // inactive cap must not change the fixed tolerance
  for (double r : ranges) {
    EXPECT_EQ(ouster_cluster::plateRecoverTolerance(r, p), p.tolerance);
  }
}

TEST(PlateRecover, RangeToleranceConnectsTwoMetreRings)
{
  auto cloud = Cloud::Ptr(new Cloud());
  for (int ring = 0; ring < 5; ++ring) {
    for (int col = 0; col < 12; ++col) {
      pcl::PointXYZI pt;
      pt.x = 2.0f; pt.y = -0.0671f + 0.0122f * col;
      pt.z = -0.39f + 0.0244f * ring; pt.intensity = 0.0f;
      cloud->push_back(pt);
    }
  }
  ouster_cluster::PlateRecoverParams p;
  p.tolerance = 0.02;
  auto fixed = ouster_cluster::recoverPlateCluster(cloud, 2.0, 0.0, -0.4, -0.28, p);
  EXPECT_GT(fixed->size(), 0u);
  EXPECT_EQ(fixed->size(), 12u);
  p.tolerance_per_m = 0.01875;
  auto adaptive = ouster_cluster::recoverPlateCluster(cloud, 2.0, 0.0, -0.4, -0.28, p);
  EXPECT_EQ(adaptive->size(), cloud->size());
}

TEST(PlateRecover, RingHeightCompensationWidensBothCropSides)
{
  for (float range : {1.0f, 2.0f, 2.3f}) {
    for (double seed_lo : {0.0, 0.028}) {
      SCOPED_TRACE(::testing::Message() << "range=" << range << " seed_lo=" << seed_lo);
      auto cloud = Cloud::Ptr(new Cloud());
      addRect(*cloud, {range, -0.07f, 0.0f}, {0, 0.14f, 0}, {0, 0, 0.084f}, 14, 3);
      ouster_cluster::PlateRecoverParams p;
      p.z_margin_below = p.z_margin_above = 0.0;
      p.maha_threshold = 0.0;
      const auto off = ouster_cluster::recoverPlateCluster(
        cloud, range, 0.0, seed_lo, seed_lo + 0.056, p);
      EXPECT_LT(off->size(), cloud->size());
      p.height_ring_comp_range = 2.0;
      const auto on = ouster_cluster::recoverPlateCluster(
        cloud, range, 0.0, seed_lo, seed_lo + 0.056, p);
      EXPECT_EQ(on->size(), range > 2.0f ? cloud->size() : off->size());
    }
  }
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
