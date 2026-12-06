// filterAnchorPoints: reflectivity-threshold anchor extraction.
#include <gtest/gtest.h>

#include "ouster_cluster/anchor_detect.hpp"

namespace oc = ouster_cluster;

namespace
{

oc::Cloud::Ptr makeCloud(std::initializer_list<float> refl)
{
  auto c = oc::Cloud::Ptr(new oc::Cloud());
  float x = 0.f;
  for (float r : refl) {
    pcl::PointXYZI p;
    p.x = x; p.y = 0.f; p.z = 0.f;
    p.intensity = r;
    c->push_back(p);
    x += 0.01f;
  }
  c->width = c->size();
  c->height = 1;
  return c;
}

}  // namespace

TEST(AnchorDetect, KeepsOnlyPointsAtOrAboveThreshold)
{
  const auto out = oc::filterAnchorPoints(makeCloud({10.f, 199.f, 200.f, 255.f}), 200.0);
  ASSERT_EQ(out->size(), 2u);
  EXPECT_FLOAT_EQ(out->points[0].intensity, 200.f);  // inclusive boundary
  EXPECT_FLOAT_EQ(out->points[1].intensity, 255.f);
}

TEST(AnchorDetect, AllBelowThresholdGivesEmpty)
{
  EXPECT_TRUE(oc::filterAnchorPoints(makeCloud({1.f, 50.f, 199.9f}), 200.0)->empty());
}

TEST(AnchorDetect, EmptyAndNullInputGiveEmpty)
{
  EXPECT_TRUE(oc::filterAnchorPoints(oc::Cloud::Ptr(new oc::Cloud()), 200.0)->empty());
  EXPECT_TRUE(oc::filterAnchorPoints(nullptr, 200.0)->empty());
}

TEST(AnchorDetect, PreservesPointOrder)
{
  const auto out = oc::filterAnchorPoints(makeCloud({250.f, 5.f, 210.f}), 200.0);
  ASSERT_EQ(out->size(), 2u);
  EXPECT_FLOAT_EQ(out->points[0].intensity, 250.f);
  EXPECT_FLOAT_EQ(out->points[1].intensity, 210.f);
}

namespace
{

// dense blob of `n` points spaced 1 cm apart starting at x0, plus helpers
// for the denoise tests (all points share y=z=0, intensity=255)
oc::Cloud::Ptr makeBlob(int n, float x0)
{
  auto c = oc::Cloud::Ptr(new oc::Cloud());
  for (int i = 0; i < n; ++i) {
    pcl::PointXYZI p;
    p.x = x0 + 0.01f * i; p.y = 0.f; p.z = 0.f;
    p.intensity = 255.f;
    c->push_back(p);
  }
  c->width = c->size();
  c->height = 1;
  return c;
}

void append(oc::Cloud::Ptr & dst, const oc::Cloud::Ptr & src)
{
  for (const auto & p : src->points) {dst->push_back(p);}
  dst->width = dst->size();
  dst->height = 1;
}

}  // namespace

TEST(AnchorClusters, DropsSparseGroupsKeepsDenseBand)
{
  // dense 20-point band at x=0, stray 3-point group 1 m away
  auto cloud = makeBlob(20, 0.f);
  append(cloud, makeBlob(3, 1.f));
  const auto bands = oc::anchorClusters(cloud, 0.05, 10);
  ASSERT_EQ(bands.size(), 1u);
  ASSERT_EQ(bands[0]->size(), 20u);
  for (const auto & p : bands[0]->points) {EXPECT_LT(p.x, 0.5f);}
}

TEST(AnchorClusters, EveryQualifyingClusterBecomesACandidate)
{
  // two qualifying blobs -> two separate candidate bands, neither merged
  auto cloud = makeBlob(15, 0.f);
  append(cloud, makeBlob(12, 1.f));
  const auto bands = oc::anchorClusters(cloud, 0.05, 10);
  ASSERT_EQ(bands.size(), 2u);
  EXPECT_EQ(bands[0]->size(), 15u);
  EXPECT_EQ(bands[1]->size(), 12u);
}

TEST(AnchorClusters, DisabledGivesWholeInputAsSingleCandidate)
{
  auto cloud = makeBlob(3, 0.f);
  ASSERT_EQ(oc::anchorClusters(cloud, 0.0, 10).size(), 1u);
  EXPECT_EQ(oc::anchorClusters(cloud, 0.0, 10)[0]->size(), 3u);
  ASSERT_EQ(oc::anchorClusters(cloud, 0.05, 0).size(), 1u);
}

TEST(AnchorClusters, AllSparseGivesNoCandidates)
{
  auto cloud = makeBlob(2, 0.f);
  append(cloud, makeBlob(2, 1.f));
  EXPECT_TRUE(oc::anchorClusters(cloud, 0.05, 5).empty());
}

TEST(AnchorClusters, PerClusterAnchorsStayInsideTheirOwnBand)
{
  // a union median would land between the blobs; per-cluster anchors must
  // each sit inside their own band
  auto cloud = makeBlob(20, 0.f);
  append(cloud, makeBlob(12, 1.f));
  const auto bands = oc::anchorClusters(cloud, 0.05, 10);
  ASSERT_EQ(bands.size(), 2u);
  oc::Anchor a0, a1;
  ASSERT_TRUE(oc::computeAnchor(bands[0], 5, 0.9, a0));
  ASSERT_TRUE(oc::computeAnchor(bands[1], 5, 0.9, a1));
  EXPECT_LT(a0.x, 0.3f);              // inside blob at x ~ 0..0.19
  EXPECT_GT(a1.x, 0.9f);              // inside blob at x ~ 1.0..1.11
  EXPECT_LT(a1.x, 1.2f);
}

namespace
{

oc::Cloud::Ptr makePoint(float x, float y, float z, float refl = 50.f)
{
  auto c = oc::Cloud::Ptr(new oc::Cloud());
  pcl::PointXYZI p;
  p.x = x; p.y = y; p.z = z;
  p.intensity = refl;
  c->push_back(p);
  c->width = 1; c->height = 1;
  return c;
}

}  // namespace

TEST(ComputeAnchor, MedianResistsBloomOutliers)
{
  // 9 tape points around (1.0, 0.5), one bloomed return 1 m off in range
  auto tape = oc::Cloud::Ptr(new oc::Cloud());
  for (int i = 0; i < 9; ++i) {
    append(tape, makePoint(1.0f + 0.005f * (i - 4), 0.5f, -0.30f + 0.01f * i, 255.f));
  }
  append(tape, makePoint(2.0f, 1.0f, -0.10f, 255.f));  // bloom stray
  oc::Anchor a;
  ASSERT_TRUE(oc::computeAnchor(tape, 5, 0.9, a));
  EXPECT_NEAR(a.x, 1.0f, 0.01f);   // median ignores the stray
  EXPECT_NEAR(a.y, 0.5f, 0.01f);
  EXPECT_NEAR(a.z, -0.22f, 0.02f); // p90 ~ tape top, not the stray's z
}

TEST(ComputeAnchor, TooFewPointsFails)
{
  oc::Anchor a;
  EXPECT_FALSE(oc::computeAnchor(makePoint(1.f, 0.f, 0.f), 5, 0.9, a));
  EXPECT_FALSE(oc::computeAnchor(nullptr, 1, 0.9, a));
}

TEST(CropBoxCandidates, KeepsOnlyBehindAndAboveAnchorInsideWindow)
{
  const oc::Anchor a{1.0f, 0.0f, -0.30f};  // anchor range = 1.0
  oc::BoxCropParams p;
  p.xy_half = 0.5;
  p.z_lo = -0.02;
  p.z_hi = 0.2;
  p.behind_margin = 0.0;
  p.refl_exclude = 100.0;
  auto cloud = oc::Cloud::Ptr(new oc::Cloud());
  append(cloud, makePoint(1.15f, 0.05f, -0.25f));        // box point (behind) -> keep
  append(cloud, makePoint(0.85f, 0.0f, -0.25f));         // in FRONT of tape -> drop
  append(cloud, makePoint(1.1f, 0.0f, -0.40f));          // below anchor (cylinder)
  append(cloud, makePoint(1.1f, 0.0f, 0.0f));            // above z_hi (clutter)
  append(cloud, makePoint(1.8f, 0.0f, -0.25f));          // outside xy window
  append(cloud, makePoint(1.0f, 0.05f, -0.28f, 255.f));  // tape point -> excluded
  const auto out = oc::cropBoxCandidates(cloud, a, p);
  ASSERT_EQ(out->size(), 1u);
  EXPECT_FLOAT_EQ(out->points[0].x, 1.15f);
}

TEST(CropBoxCandidates, BehindMarginDisabledByLargeNegative)
{
  const oc::Anchor a{1.0f, 0.0f, -0.30f};
  oc::BoxCropParams p;
  p.behind_margin = -100.0;  // effectively no range gate
  auto cloud = makePoint(0.85f, 0.0f, -0.25f);  // in front, otherwise valid
  EXPECT_EQ(oc::cropBoxCandidates(cloud, a, p)->size(), 1u);
}
