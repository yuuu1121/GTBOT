#include <gtest/gtest.h>
#include "ouster_cluster/step_block_icp.hpp"

namespace
{
namespace oc = ouster_cluster;
namespace si = oc::step_icp;
const oc::TriMesh mesh = oc::loadBinaryStl(STEP_BLOCK_MODEL);
const auto faces = oc::selectFitFaces(mesh);
struct Scene
{
  oc::OrganizedCloud cloud;
  oc::StepBlockResult detection;
  std::vector<si::Ray> rays;
  si::Vec5 x;
  double z = -.4;
};
Scene scene(int width = 2048)
{
  Scene s; s.x << 2, 0, 0, 0, 25 * M_PI / 180;
  auto & c = s.cloud; c.width = width; c.height = 32;
  const int size = c.width * c.height;
  c.x.resize(size); c.y.resize(size); c.z.resize(size);
  c.valid.resize(size); c.range.resize(size); c.refl.resize(size);
  const si::Pose pose(s.x, s.z);
  for (int row = 0; row < c.height; ++row) {
    const double elevation = (-12.0 + .5 * row) * M_PI / 180;
    for (int col = -30; col <= 30; ++col) {
      const double az = (col + .27) * 2 * M_PI / width;
      const Eigen::Vector3d o(.027116 * std::cos(az), .027116 * std::sin(az), 0);
      const Eigen::Vector3d d(std::cos(elevation) * std::cos(az), std::cos(elevation) * std::sin(az), std::sin(elevation));
      const Eigen::Vector3d mo = pose.R.transpose() * (o - pose.t), md = pose.R.transpose() * d;
      double nearest = 5; int hit = -1;
      for (std::size_t i = 0; i < mesh.a.size(); ++i) {
        double rho;
        if (si::intersect(mo, md, mesh.a[i], mesh.b[i], mesh.c[i], rho) && rho < nearest) {
          nearest = rho; hit = static_cast<int>(i);
        }
      }
      const int index = row * width + (col + width) % width;
      const Eigen::Vector3d point = o + nearest * d;
      c.x[index] = point.x(); c.y[index] = point.y(); c.z[index] = point.z();
      c.range[index] = nearest; c.valid[index] = 1;
      if (std::find(faces.begin(), faces.end(), hit) == faces.end()) {continue;}
      auto ray = si::recoverRay(point, .027116); ray.index = index; ray.band = si::boxId(mesh, hit) + 1;
      s.rays.push_back(ray);
      s.detection.roi_idx.push_back(index); s.detection.roi_band.push_back(ray.band);
      s.detection.roi_edge.push_back(0);
    }
  }
  s.detection.valid = true; s.detection.base_center = {2, 0, s.z};
  s.detection.zbase = s.z + .05; s.detection.yaw_h = s.x[4];
  return s;
}
std::vector<si::EdgeWeight> weights(const Scene & s, const oc::StepBlockIcpParams & p)
{
  return si::edgeWeights(s.cloud, s.rays, mesh, si::prepareTriangles(mesh, faces),
    si::physicalFaceIds(mesh, faces), si::Pose(s.x, s.z), p);
}
}

TEST(StepBlockEdgeWeight, DisabledPreservesSyntheticSolverAndLegacySoft)
{
  const auto s = scene();
  oc::StepBlockIcpParams a, b;
  a.grazing_soft_deg = 50; a.grazing_soft_gain = 2;
  b = a; b.edge_lambda_sil = 8; b.edge_lambda_cor = 7;
  b.edge_lambda_row = 6; b.edge_L_row = 5; b.edge_alpha0_deg = 0;
  oc::TiltPrior ta, tb;
  const auto ra = oc::icpStepBlock(s.cloud, s.detection, mesh, faces, a, ta);
  const auto rb = oc::icpStepBlock(s.cloud, s.detection, mesh, faces, b, tb);
  ASSERT_GT(ra.n_hit, 12);
  EXPECT_EQ(ra.valid, rb.valid); EXPECT_EQ(ra.n_hit, rb.n_hit);
  EXPECT_EQ(ra.yaw, rb.yaw); EXPECT_EQ(ra.cost, rb.cost);
  EXPECT_TRUE(ra.t == rb.t); EXPECT_TRUE(ra.cov == rb.cov);
}

TEST(StepBlockEdgeWeight, PhysicalFacesMergeDiagonalsButNotParallelOffsets)
{
  auto m = mesh;
  const auto ids = si::physicalFaceIds(m, faces);
  int diagonals = 0;
  for (int i : faces) {
    for (int j : faces) {
      if (i >= j || si::boxId(m, i) != si::boxId(m, j)) {continue;}
      if ((m.n[i] - m.n[j]).norm() < 1e-6 && std::abs(m.n[i].dot(m.a[i] - m.a[j])) < 1e-6) {
        EXPECT_EQ(ids[i], ids[j]); ++diagonals;
      }
    }
  }
  ASSERT_GT(diagonals, 0);
  const int i = faces.front();
  m.a.push_back(m.a[i] + .01 * m.n[i]); m.b.push_back(m.b[i] + .01 * m.n[i]);
  m.c.push_back(m.c[i] + .01 * m.n[i]); m.n.push_back(m.n[i]);
  auto extended = faces; extended.push_back(static_cast<int>(m.a.size()) - 1);
  const auto shifted = si::physicalFaceIds(m, extended);
  EXPECT_NE(shifted[i], shifted.back());
}

TEST(StepBlockEdgeWeight, SilhouetteCornerFrontAndBoundaryRing)
{
  const auto s = scene();
  oc::StepBlockIcpParams p; p.edge_weight_L = 3;
  const auto w = weights(s, p);
  int front = 0, row = 0, sil = 0, cor = 0;
  double silhouette = 0, corner = 0;
  for (const auto & v : w) {
    if (!v.hit) {continue;}
    if (v.alpha_deg < 50 && v.d_row >= 1) {EXPECT_DOUBLE_EQ(v.s, 1); ++front;}
    if (v.d_row == 0 && v.alpha_deg < 50) {EXPECT_DOUBLE_EQ(v.s, 1.5); ++row;}
    if (v.alpha_deg >= 65 && v.d_row >= 1 && v.d_sil == 0 && v.d_cor >= 3) {
      silhouette = v.s; ++sil;
    }
    if (v.alpha_deg >= 65 && v.d_row >= 1 && v.d_cor == 0 && v.d_sil >= 3) {
      corner = v.s; ++cor;
    }
  }
  ASSERT_GT(front, 0); ASSERT_GT(row, 0); ASSERT_GT(sil, 0); ASSERT_GT(cor, 0);
  EXPECT_GT(silhouette, corner); EXPECT_DOUBLE_EQ(silhouette, 2.5); EXPECT_DOUBLE_EQ(corner, 1.5);
}

TEST(StepBlockEdgeWeight, AngularDistanceScalesAndWrapsAtScanSeam)
{
  for (int width : {2048, 1024}) {
    const auto s = scene(width);
    oc::StepBlockIcpParams p; p.edge_weight_L = 3;
    const auto w = weights(s, p);
    double smallest = 1e30; bool seam = false;
    for (std::size_t j = 0; j < w.size(); ++j) {
      if (w[j].d_sil > 1e-6) {smallest = std::min(smallest, w[j].d_sil);}
      if (s.rays[j].index % width == 0 && std::isfinite(w[j].d_sil)) {seam = true;}
    }
    EXPECT_NEAR(smallest, 2048.0 / width, 1e-9); EXPECT_TRUE(seam);
  }
}

TEST(StepBlockEdgeWeight, RoiCropAndSingleInvalidHoleDoNotSeedSilhouette)
{
  auto s = scene();
  // Crop the candidate ROI while preserving adjacent raw cloud returns.
  const auto victim = std::find_if(s.rays.begin(), s.rays.end(), [&](const auto & ray) {
      return ray.band == 1 && ray.index % s.cloud.width == 0;
    });
  ASSERT_NE(victim, s.rays.end());
  const int index = victim->index;
  s.rays.erase(victim);
  oc::StepBlockIcpParams p; p.edge_weight_L = 3;
  auto w = weights(s, p);
  for (std::size_t j = 0; j < s.rays.size(); ++j) {
    if (s.rays[j].index == index + 1 || s.rays[j].index == index + s.cloud.width - 1) {
      EXPECT_GT(w[j].d_sil, 0);
    }
  }
  s.cloud.valid[index] = 0;
  w = weights(s, p);
  for (std::size_t j = 0; j < s.rays.size(); ++j) {
    if (s.rays[j].index == index + 1 || s.rays[j].index == index + s.cloud.width - 1) {
      EXPECT_GT(w[j].d_sil, 0);
    }
  }
}

TEST(StepBlockEdgeWeight, FrozenSigmaJacobianAndBracketInvariance)
{
  const auto s = scene();
  oc::StepBlockIcpParams p; p.edge_weight_L = 3; p.grazing_soft_deg = 1; p.grazing_soft_gain = 20;
  const auto w = weights(s, p);
  const auto triangles = si::prepareTriangles(mesh, faces); const auto edges = si::modelEdges(mesh, faces);
  const auto brackets = si::extentBrackets(s.cloud, s.rays, p.bands.roi_range_depth);
  auto unweighted = w;
  for (auto & v : unweighted) {v.s = 1;}
  const auto a = si::evaluate(s.rays, mesh, faces, edges, s.x, s.z, p, 1, 1,
    &brackets, &triangles, nullptr, nullptr, &w);
  const auto b = si::evaluate(s.rays, mesh, faces, edges, s.x, s.z, p, 1, 1,
    &brackets, &triangles, nullptr, nullptr, &unweighted);
  EXPECT_EQ(a.hits, b.hits); EXPECT_EQ(a.extents, b.extents);
  EXPECT_DOUBLE_EQ(a.extent_chi2, b.extent_chi2);
  const auto selected = std::find_if(w.begin(), w.end(), [](const auto & v) {return v.hit && v.s > 1;});
  ASSERT_NE(selected, w.end());
  const auto & ray = s.rays[selected - w.begin()]; const int face = selected->triangle;
  auto x = s.x; x[0] += .001;
  si::Vec5 jac;
  si::faceResidual(ray, si::Pose(x, s.z), mesh.a[face], mesh.n[face], p, &jac, selected->s);
  for (int dim = 0; dim < 5; ++dim) {
    auto plus = x, minus = x; plus[dim] += 1e-7; minus[dim] -= 1e-7;
    const double numeric = (si::faceResidual(ray, si::Pose(plus, s.z), mesh.a[face], mesh.n[face], p, nullptr, selected->s) -
      si::faceResidual(ray, si::Pose(minus, s.z), mesh.a[face], mesh.n[face], p, nullptr, selected->s)) / 2e-7;
    EXPECT_NEAR(jac[dim], numeric, 1e-5);
  }
  auto no_soft = p; no_soft.grazing_soft_deg = 0;
  EXPECT_DOUBLE_EQ(si::faceResidual(ray, si::Pose(x, s.z), mesh.a[face], mesh.n[face], p, nullptr, selected->s),
    si::faceResidual(ray, si::Pose(x, s.z), mesh.a[face], mesh.n[face], no_soft, nullptr, selected->s));
}

TEST(StepBlockEdgeWeight, CroppedEndpointWithRawReturnBeyondHoleIsNotSilhouette)
{
  auto s = scene();
  const int width = s.cloud.width;
  const auto middle = std::find_if(s.rays.begin(), s.rays.end(), [&](const auto & r) {
      return r.band == 1 && r.index % width == 0;
    });
  ASSERT_NE(middle, s.rays.end());
  const int index = middle->index, row = index / width;
  ASSERT_TRUE(s.cloud.valid[index + 1]); ASSERT_TRUE(s.cloud.valid[index + 2]);
  // Only the left part remains in ROI. The raw cloud proves it was a crop.
  s.rays.erase(std::remove_if(s.rays.begin(), s.rays.end(), [&](const auto & r) {
      return r.index / width == row && r.index % width > 0 && r.index % width < width / 2;
    }), s.rays.end());
  oc::StepBlockIcpParams p; p.edge_weight_L = 3;
  const auto slot = std::find_if(s.rays.begin(), s.rays.end(), [&](const auto & r) {return r.index == index;}) - s.rays.begin();
  auto w = weights(s, p);
  EXPECT_GT(w[slot].d_sil, 0);
  s.cloud.valid[index + 1] = 0;
  w = weights(s, p);
  EXPECT_GT(w[slot].d_sil, 0);
  // A true observed background jump must still seed the endpoint.
  s.cloud.valid[index + 1] = 1;
  s.cloud.x[index + 1] *= 2; s.cloud.y[index + 1] *= 2;
  w = weights(s, p);
  EXPECT_DOUBLE_EQ(w[slot].d_sil, 0);
}

TEST(StepBlockEdgeWeight, TrialPoseKeepsCorrespondencesUntilOuterRefresh)
{
  const auto s = scene();
  oc::StepBlockIcpParams p; p.edge_weight_L = 3;
  const auto w = weights(s, p); const auto triangles = si::prepareTriangles(mesh, faces);
  const auto edges = si::modelEdges(mesh, faces);
  const auto a = si::evaluate(s.rays, mesh, faces, edges, s.x, s.z, p, 1, 1,
    nullptr, &triangles, nullptr, nullptr, &w);
  auto trial = s.x; trial[1] += .2;
  const auto b = si::evaluate(s.rays, mesh, faces, edges, trial, s.z, p, 1, 1,
    nullptr, &triangles, nullptr, nullptr, &w);
  const auto refreshed = si::edgeWeights(s.cloud, s.rays, mesh, triangles,
    si::physicalFaceIds(mesh, faces), si::Pose(trial, s.z), p);
  const auto c = si::evaluate(s.rays, mesh, faces, edges, trial, s.z, p, 1, 1,
    nullptr, &triangles, nullptr, nullptr, &refreshed);
  EXPECT_EQ(a.hit_idx, b.hit_idx); EXPECT_EQ(a.hit_faces, b.hit_faces);
  EXPECT_GT(a.hits, c.hits); EXPECT_GT(b.cost, a.cost);
}

TEST(StepBlockEdgeWeight, EnabledSolverRecoversPerturbedExactScene)
{
  auto s = scene();
  s.detection.base_center.x() += .003; s.detection.yaw_h += .7 * M_PI / 180;
  oc::StepBlockIcpParams p; p.edge_weight_L = 3; p.tilt_mode = "frozen";
  p.extent_enable = false; p.silhouette_enable = false;
  oc::TiltPrior tilt;
  const auto result = oc::icpStepBlock(s.cloud, s.detection, mesh, faces, p, tilt);
  ASSERT_TRUE(result.valid) << result.verdict;
  EXPECT_NEAR(result.yaw, s.x[4], 1e-4);
  EXPECT_NEAR(result.t.x(), s.x[0], 1e-5); EXPECT_NEAR(result.t.y(), s.x[1], 1e-5);
}
