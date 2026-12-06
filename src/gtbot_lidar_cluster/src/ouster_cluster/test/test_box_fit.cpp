// BEV rectangle fitting + absolute-length gates (box_fit.hpp), plus the
// single-face fallback through the EXISTING line-segment extractor — the
// "sliver" test proves the extractor + MAD refine handle a dominant face
// with the adjacent face slightly visible (the corner case that motivated
// the fallback design).
#include <gtest/gtest.h>

#include <cmath>

#include "ouster_cluster/bev_lines.hpp"
#include "ouster_cluster/box_fit.hpp"

namespace oc = ouster_cluster;

namespace
{

// vertical face in BEV: points along direction `yaw` for `length`, swept in
// z over [z0, z0+h], with deterministic millimetre-scale thickness jitter
void addFace(
  oc::Cloud::Ptr & cloud, double x0, double y0, double yaw,
  double length, double h, double z0,
  int n_along = 32, int n_z = 6)
{
  const double c = std::cos(yaw), s = std::sin(yaw);
  int k = 0;
  for (int i = 0; i < n_along; ++i) {
    const double t = length * i / (n_along - 1);
    for (int j = 0; j < n_z; ++j, ++k) {
      const double jit = ((k * 7) % 5 - 2) * 0.001;  // +/-2 mm, deterministic
      pcl::PointXYZI p;
      p.x = static_cast<float>(x0 + t * c - jit * s);
      p.y = static_cast<float>(y0 + t * s + jit * c);
      p.z = static_cast<float>(z0 + h * j / (n_z - 1));
      p.intensity = 50.f;
      cloud->push_back(p);
    }
  }
  cloud->width = cloud->size();
  cloud->height = 1;
}

double angDiffAxis(double a, double b)  // axis (mod pi) difference
{
  double d = std::fabs(std::fmod(a - b, M_PI));
  return std::min(d, M_PI - d);
}

}  // namespace

TEST(FitRectangle, LShapeRecoversYawAndBothExtents)
{
  // 16 cm face at yaw=30 deg + 9 cm side face perpendicular, sharing a corner
  auto cloud = oc::Cloud::Ptr(new oc::Cloud());
  const double yaw = 30.0 * M_PI / 180.0;
  addFace(cloud, 1.0, 0.5, yaw, 0.16, 0.08, -0.30);
  addFace(cloud, 1.0, 0.5, yaw + M_PI_2, 0.09, 0.08, -0.30);
  oc::RectFit r;
  ASSERT_TRUE(oc::fitRectangle(*cloud, 1.0, r));
  EXPECT_NEAR(r.len_major, 0.16, 0.015);
  EXPECT_NEAR(r.len_minor, 0.09, 0.015);
  EXPECT_LT(angDiffAxis(r.yaw_major, yaw), 3.0 * M_PI / 180.0);

  const auto f = oc::classifyBoxFit(r, 0.08, oc::BoxFitParams{});
  ASSERT_TRUE(f.valid);
  EXPECT_FALSE(f.single_face);
  // normal axis = depth (minor) axis = yaw + 90 deg
  EXPECT_LT(angDiffAxis(f.yaw_normal, yaw + M_PI_2), 3.0 * M_PI / 180.0);
}

TEST(FitRectangle, StragglersCannotStretchTheRectangle)
{
  // L-shape plus two stragglers past the ends of the 16 face: min/max
  // extents would report a ~20 cm major side (the two-face shake), the
  // end-trimmed extents must stay at ~16 cm
  auto cloud = oc::Cloud::Ptr(new oc::Cloud());
  const double yaw = 30.0 * M_PI / 180.0;
  addFace(cloud, 1.0, 0.5, yaw, 0.16, 0.08, -0.30);
  addFace(cloud, 1.0, 0.5, yaw + M_PI_2, 0.09, 0.08, -0.30);
  pcl::PointXYZI s;
  s.z = -0.26f;
  s.intensity = 50.f;
  s.x = static_cast<float>(1.0 + 0.20 * std::cos(yaw));
  s.y = static_cast<float>(0.5 + 0.20 * std::sin(yaw));
  cloud->push_back(s);
  s.x = static_cast<float>(1.0 - 0.03 * std::cos(yaw));
  s.y = static_cast<float>(0.5 - 0.03 * std::sin(yaw));
  cloud->push_back(s);
  cloud->width = cloud->size();
  cloud->height = 1;

  oc::RectFit r;
  ASSERT_TRUE(oc::fitRectangle(*cloud, 1.0, r));
  EXPECT_LT(r.len_major, 0.175);          // stragglers shed, not bounding-boxed
  EXPECT_NEAR(r.len_major, 0.16, 0.015);
  EXPECT_NEAR(r.len_minor, 0.09, 0.02);
}

TEST(ClassifyBoxFit, OrGatePassesWithOneConsistentSide)
{
  oc::BoxFitParams p;
  oc::RectFit r;
  r.yaw_major = 0.0;
  r.len_major = 0.11;  // grazing-shortened 16 face: outside 16±3
  r.len_minor = 0.088; // but the 9 side reads true -> OR gate passes
  const auto f = oc::classifyBoxFit(r, 0.08, p);
  EXPECT_TRUE(f.valid);
  EXPECT_FALSE(f.matched_a);  // which gate carried the decision is reported
  EXPECT_TRUE(f.matched_b);
}

TEST(ClassifyBoxFit, HardCapsRejectOversize)
{
  oc::BoxFitParams p;
  oc::RectFit r;
  r.len_major = 0.30;  // wall fragment: longer than the box can ever measure
  r.len_minor = 0.09;
  EXPECT_FALSE(oc::classifyBoxFit(r, 0.08, p).valid);
  r.len_major = 0.16;
  r.len_minor = 0.13;  // minor beyond 9+tol
  EXPECT_FALSE(oc::classifyBoxFit(r, 0.08, p).valid);
}

TEST(ClassifyBoxFit, HeightBandRejects)
{
  oc::RectFit r;
  r.len_major = 0.16;
  r.len_minor = 0.09;
  EXPECT_FALSE(oc::classifyBoxFit(r, 0.20, oc::BoxFitParams{}).valid);
}

TEST(ClassifyBoxFit, ThinRectangleFlagsSingleFace)
{
  auto cloud = oc::Cloud::Ptr(new oc::Cloud());
  addFace(cloud, 1.0, 0.5, 0.4, 0.16, 0.08, -0.30);  // one face only
  oc::RectFit r;
  ASSERT_TRUE(oc::fitRectangle(*cloud, 1.0, r));
  EXPECT_LT(r.len_minor, 0.02);  // just the thickness jitter
  const auto f = oc::classifyBoxFit(r, 0.08, oc::BoxFitParams{});
  EXPECT_FALSE(f.valid);
  EXPECT_TRUE(f.single_face);
}

TEST(ClassifySegmentLength, AbsoluteGates)
{
  oc::BoxFitParams p;
  double yn = 0.0;
  EXPECT_EQ(oc::classifySegmentLength(0.155, 0.5, p, yn), 1);  // 16 face
  EXPECT_NEAR(yn, 0.5 + M_PI_2, 1e-9);                         // normal = perp
  EXPECT_EQ(oc::classifySegmentLength(0.095, 0.5, p, yn), 2);  // 9 side face
  EXPECT_NEAR(yn, 0.5, 1e-9);                                  // normal = itself
  EXPECT_EQ(oc::classifySegmentLength(0.125, 0.5, p, yn), 0);  // between gates
  EXPECT_EQ(oc::classifySegmentLength(0.30, 0.5, p, yn), 0);   // oversize
}

// The user-raised corner case: dominant 16 cm face + the adjacent face only
// SLIGHTLY visible (3 cm sliver at the corner). The existing extractor keeps
// them as one component; the MAD-trimming refine must shed the sliver so the
// direction snaps back to the dominant face.
TEST(SingleFacePath, SliverOfAdjacentFaceIsShedByExistingExtractor)
{
  auto cloud = oc::Cloud::Ptr(new oc::Cloud());
  const double yaw = 25.0 * M_PI / 180.0;
  addFace(cloud, 1.0, 0.5, yaw, 0.16, 0.08, -0.30);
  addFace(cloud, 1.0, 0.5, yaw + M_PI_2, 0.03, 0.08, -0.30, 8, 6);  // sliver

  oc::BevLineParams lp;
  lp.cell_size = 0.03;
  lp.min_cells = 3;
  lp.max_width = 0.07;   // sliver must not kill the component
  lp.min_length = 0.05;
  lp.max_length = 0.25;
  const auto segs = oc::extractBevLineSegments(cloud, lp);
  ASSERT_FALSE(segs.empty());
  // longest segment = the face (+ sliver bias before refine)
  const auto & coarse = *std::max_element(
    segs.begin(), segs.end(),
    [](const oc::BevSegment & a, const oc::BevSegment & b) {
      return std::hypot(a.x1 - a.x0, a.y1 - a.y0) <
             std::hypot(b.x1 - b.x0, b.y1 - b.y0);
    });

  oc::BevRefineParams rp;
  rp.band = 0.03;
  rp.min_points = 10;
  const auto seg = oc::refineBevSegment(coarse, cloud, rp);
  const double len = std::hypot(seg.x1 - seg.x0, seg.y1 - seg.y0);
  const double dir = std::atan2(seg.y1 - seg.y0, seg.x1 - seg.x0);
  EXPECT_NEAR(len, 0.16, 0.02);                             // 16 gate passes
  EXPECT_LT(angDiffAxis(dir, yaw), 5.0 * M_PI / 180.0);     // sliver shed

  double yn = 0.0;
  ASSERT_TRUE(oc::classifySegmentLength(len, dir, oc::BoxFitParams{}, yn));
  EXPECT_LT(angDiffAxis(yn, yaw + M_PI_2), 5.0 * M_PI / 180.0);
}

TEST(MeasureAxisExtent, NineFaceMeasuredOrthogonallyWithoutSixteenPoints)
{
  // L-shape: the 9 face must measure ~9 cm along the FIXED perpendicular
  // axis, with the 16-face points assigned away by nearest-line splitting
  // (a band exclusion would also eat the corner-side of the true 9 face)
  auto cloud = oc::Cloud::Ptr(new oc::Cloud());
  const double yaw = 30.0 * M_PI / 180.0;
  addFace(cloud, 1.0, 0.5, yaw, 0.16, 0.08, -0.30);
  addFace(cloud, 1.0, 0.5, yaw + M_PI_2, 0.09, 0.08, -0.30);
  const Eigen::Vector2d d16(std::cos(yaw), std::sin(yaw));
  const Eigen::Vector2d d9(-std::sin(yaw), std::cos(yaw));
  const Eigen::Vector2d corner(1.0, 0.5);
  const Eigen::Vector2d origin = corner + 0.045 * d9;   // mid of the 9 face
  const Eigen::Vector2d m16 = corner + 0.08 * d16;      // mid of the 16 face
  double len = 0.0;
  Eigen::Vector2d p0, p1;
  ASSERT_TRUE(
    oc::measureAxisExtent(
      *cloud, origin, yaw + M_PI_2, 0.03, m16, yaw, 0.03, 10, len, p0, p1));
  EXPECT_NEAR(len, 0.09, 0.015);
  // direction is the given axis by construction; endpoints lie on it
  EXPECT_NEAR((p1 - p0).normalized().dot(d9) * (p1 - p0).norm(),
    (p1 - p0).norm(), 1e-9);
}

TEST(RobustZBand, StrayCannotStretchHeight)
{
  auto cloud = oc::Cloud::Ptr(new oc::Cloud());
  addFace(cloud, 1.0, 0.0, 0.0, 0.16, 0.08, -0.30);
  pcl::PointXYZI stray;
  stray.x = 1.0f; stray.y = 0.0f; stray.z = 0.5f; stray.intensity = 50.f;
  cloud->push_back(stray);
  float lo = 0.f, hi = 0.f;
  oc::robustZBand(*cloud, lo, hi);
  EXPECT_NEAR(hi - lo, 0.08f, 0.02f);  // ~8 cm despite the stray at z=0.5
}
