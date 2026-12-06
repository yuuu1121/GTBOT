#include <gtest/gtest.h>
#include <random>
#include "ouster_cluster/step_block_icp.hpp"

namespace
{
namespace oc = ouster_cluster;
namespace si = oc::step_icp;
const oc::TriMesh mesh = oc::loadBinaryStl(STEP_BLOCK_MODEL);
const auto faces = oc::selectFitFaces(mesh);
constexpr double rad = M_PI / 180;
struct Scene {oc::OrganizedCloud cloud; oc::StepBlockResult detection; si::Vec5 truth; double z = -0.40;};
Scene sample(double range, double yaw, double noise = 0, int seed = 1,
  double roll = 0, double pitch = 0, double lateral = 0)
{
  Scene s; s.truth << range, lateral, roll, pitch, yaw;
  const si::Pose pose(s.truth, s.z);
  std::mt19937 rng(seed); std::normal_distribution<double> gaussian(0, noise);
  const double offset = oc::StepBlockIcpParams{}.beam_origin_offset;
  std::uniform_real_distribution<double> phase_distribution(0, 1);
  const double phase = phase_distribution(rng);
  auto & cloud = s.cloud; cloud.width = 1024; cloud.height = 128;
  const int size = cloud.width * cloud.height;
  cloud.x.resize(size); cloud.y.resize(size); cloud.z.resize(size);
  cloud.valid.resize(size); cloud.range.resize(size); cloud.refl.resize(size);
  // Organized OS0 grid with a uniform sub-column phase: edges lie between rays.
  for (int ring = 0; ring < 128; ++ring) {
    const double elevation = (-45.0 + 90.0 * ring / 127) * rad;
    for (int col = -12; col <= 12; ++col) {
      const double az = (col + phase) * 2 * M_PI / 1024;
      const Eigen::Vector3d o(offset * std::cos(az), offset * std::sin(az), 0);
      const Eigen::Vector3d d(std::cos(elevation) * std::cos(az), std::cos(elevation) * std::sin(az), std::sin(elevation));
      const Eigen::Vector3d mo = pose.R.transpose() * (o - pose.t), md = pose.R.transpose() * d;
      double near = 1e30; int hit = -1;
      for (std::size_t i = 0; i < mesh.a.size(); ++i) {
        double rho;
        if (si::intersect(mo, md, mesh.a[i], mesh.b[i], mesh.c[i], rho) && rho < near) {near = rho; hit = static_cast<int>(i);}
      }
      if (hit < 0) {continue;}
      const int band = std::find(faces.begin(), faces.end(), hit) == faces.end() ? 0 : si::boxId(mesh, hit) + 1;
      const int index = ring * cloud.width + (col + cloud.width) % cloud.width;
      const Eigen::Vector3d point = o + (near + gaussian(rng)) * d;
      cloud.x[index] = point.x(); cloud.y[index] = point.y(); cloud.z[index] = point.z();
      cloud.valid[index] = 1; cloud.range[index] = point.norm();
      s.detection.roi_idx.push_back(index); s.detection.roi_band.push_back(band);
      s.detection.roi_edge.push_back(false);
    }
  }
  s.detection.valid = true; s.detection.base_center = {range, lateral, s.z};
  s.detection.zbase = s.z + 0.05; s.detection.yaw_h = yaw;
  return s;
}

}  // namespace
oc::StepBlockIcpResult run(Scene & scene, const oc::StepBlockIcpParams & p)
{oc::TiltPrior tilt; return oc::icpStepBlock(scene.cloud, scene.detection, mesh, faces, p, tilt);}
TEST(StepBlockQuadrant, DetectorModeKeepsDetectorQuadrant)
{
  auto scene = sample(2.0, 0, .001);
  oc::StepBlockIcpParams p;
  const auto r = run(scene, p);
  EXPECT_EQ(r.k, 0); EXPECT_FALSE(r.quadrant_conflict); EXPECT_EQ(r.cost_best_k, 0);
  EXPECT_GT(r.cost_margin, 0);
}
TEST(StepBlockQuadrant, ConflictMatchesCostBestCandidate)
{
  auto scene = sample(2.0, 0, .001);
  scene.detection.yaw_h = 90 * rad;  // detector quadrant deliberately wrong
  oc::StepBlockIcpParams p;
  const auto d = run(scene, p);
  p.quadrant_mode = "cost";
  const auto c = run(scene, p);
  EXPECT_EQ(d.k, 0);
  EXPECT_EQ(d.cost_best_k, c.k);
  EXPECT_EQ(d.quadrant_conflict, c.k != 0);
  EXPECT_TRUE(d.quadrant_conflict);
  EXPECT_LT(d.cost_margin, 0);
  EXPECT_FALSE(c.quadrant_conflict);
}
