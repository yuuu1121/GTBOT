#ifndef OUSTER_CLUSTER__STEP_BLOCK_ICP_HPP_
#define OUSTER_CLUSTER__STEP_BLOCK_ICP_HPP_

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <Eigen/LU>
#include <map>
#include <array>
#include <atomic>
#include <cstring>
#include <exception>
#include <fstream>
#include <stdexcept>
#include <thread>
#include <unordered_map>
#include "ouster_cluster/step_block_detect.hpp"

namespace ouster_cluster
{
struct TriMesh {std::vector<Eigen::Vector3d> a, b, c, n;};

inline TriMesh loadBinaryStl(const std::string & path, double scale = 1e-3)
{
  std::ifstream in(path, std::ios::binary | std::ios::ate);
  if (!in) {throw std::runtime_error("cannot open binary STL: " + path);}
  const auto size = in.tellg();
  if (size < 84 || !std::isfinite(scale) || scale <= 0) {
    throw std::runtime_error("invalid binary STL: " + path);
  }
  in.seekg(80);
  auto read32 = [&]() {
      unsigned char bytes[4];
      in.read(reinterpret_cast<char *>(bytes), 4);
      return uint32_t(bytes[0]) | uint32_t(bytes[1]) << 8 |
             uint32_t(bytes[2]) << 16 | uint32_t(bytes[3]) << 24;
    };
  const uint32_t count = read32();
  if (count == 0 || uint64_t(size) != 84 + uint64_t(count) * 50) {
    throw std::runtime_error("STL is ASCII or has an invalid triangle count/size: " + path);
  }
  TriMesh mesh;
  auto vector = [&]() {
      Eigen::Vector3d v;
      for (int j = 0; j < 3; ++j) {
        const uint32_t bits = read32(); float f; std::memcpy(&f, &bits, 4); v[j] = f;
      }
      return v;
    };
  for (uint32_t i = 0; i < count; ++i) {
    Eigen::Vector3d n = vector();
    const Eigen::Vector3d a = vector() * scale, b = vector() * scale, c = vector() * scale;
    in.ignore(2);
    if (n.squaredNorm() == 0) {n = (b - a).cross(c - a);}
    if (!a.allFinite() || !b.allFinite() || !c.allFinite() || !n.allFinite() || n.norm() == 0) {
      throw std::runtime_error("invalid STL triangle: " + path);
    }
    mesh.a.push_back(a); mesh.b.push_back(b); mesh.c.push_back(c); mesh.n.push_back(n.normalized());
  }
  return mesh;
}

inline std::vector<int> selectFitFaces(const TriMesh & mesh)
{
  std::vector<int> faces;
  for (std::size_t i = 0; i < mesh.a.size(); ++i) {
    if (std::abs(mesh.n[i].z()) < 1e-3 &&
      std::min({mesh.a[i].z(), mesh.b[i].z(), mesh.c[i].z()}) >= 0.05 - 1e-4)
    {faces.push_back(static_cast<int>(i));}
  }
  return faces;
}

struct StepBlockIcpParams
{
  double beam_origin_offset = 0.027116, sigma_r = 0.0041;
  double angular_floor_deg = 0.01, surface_floor = 0.0005, gate_range = 0.03;
  // sigma_r(alpha) = sigma_r / |cos alpha|^k: 0 = constant range noise (default), 1 = the projected
  // range term no longer depends on incidence (equal face weighting).
  double sigma_r_incidence_exp = 0;
  // Face hits with incidence above this angle are ignored (neither hit nor miss). 0 = off: only the
  // legacy |cos| < 0.1 (84 deg) miss gate applies. Motivated by the scan-order range displacement
  // measured on faces beyond ~60 deg (status log 2026-09-28).
  double max_incidence_deg = 0;
  // Soft alternative to max_incidence_deg: face points with incidence above grazing_soft_deg get
  // their sigma multiplied by 1 + grazing_soft_gain * (incidence - grazing_soft_deg) / 15 deg.
  // The factor is held fixed in the Jacobian (IRLS-style weight). 0 = off.
  double grazing_soft_deg = 0, grazing_soft_gain = 1;
  // Compact edge-distance weighting of face sigma only; 0 preserves the legacy solver.
  double edge_weight_L = 0, edge_lambda_sil = 1.5, edge_lambda_cor = 0.5;
  double edge_lambda_row = 0.5, edge_L_row = 1, edge_alpha0_deg = 50;
  double huber_delta = 2.5, tilt_process_std_deg = 0.1, ambiguity_margin = 0.15;
  int min_hits = 12, max_iter = 12;
  int threads = 1;   // threads that share the hypothesis solves (at most 4 at a time); same result for any value
  int cov_model = 0;  // 0: legacy posterior (default), 1: experimental row/column covariance.
  // 12 uniformly spread lower-face points at 2.7 m: H_yaw / 4 (rad^-2).
  double silhouette_gate = 0.05, yaw_info_min = 0.115 * 0.115 / (4 * 0.0041 * 0.0041);
  std::string tilt_mode = "estimate";
  bool silhouette_enable = true, silhouette_always_on = false, edge_transition_guard = false;
  bool extent_enable = true, bracket_hinge_penalty = false;
  std::string bracket_gate_mode = "off";
  bool collect_diagnostics = false, collect_yaw_profile = false;
  // "detector": final k is always 0 (detector quadrant); "cost": lowest-cost candidate.
  std::string quadrant_mode = "detector";
  bool support_tilt_enable = true;
  double support_tilt_roll_deg = 0, support_tilt_pitch_deg = 0;
  double support_tilt_std_deg = 1.0, support_tilt_limit_deg = 5.0;
  StepBlockParams bands;  // Only trim/low_h/up_h define fixed band-4 edge membership.
};
struct TiltPrior
{
  Eigen::Vector2d mean = Eigen::Vector2d::Zero();
  Eigen::Matrix2d cov = Eigen::Matrix2d::Identity() * std::pow(3 * M_PI / 180, 2);
};
struct StepBlockBracketDiagnostic
{
  int row = 0, band = 0, side = 0, edge_id = -1;
  bool outer_valid = false;
  double residual_mm = 0, sigma_mm = 0;
};
struct StepBlockFaceDiagnostic
{
  int index = -1, band = 0;
  bool excluded = false, hit = false;
  int face_id = -1;
  double alpha_deg = 0, d_sil = std::numeric_limits<double>::infinity();
  double d_cor = std::numeric_limits<double>::infinity();
  double d_row = std::numeric_limits<double>::infinity(), s = 1;
  std::string reason;
};
struct StepBlockYawProfile
{
  double offset_deg = 0, cost = 0;
  int hits = 0, misses = 0, association_changes = 0;
  double face_ls_cost = 0, brackets_off_cost = 0;
  double range_fixed_sigma_cost = 0, range_propagated_cost = 0;
  std::vector<std::array<int, 3>> transitions;
};
struct StepBlockHypothesisDiagnostic
{
  int pass = 0, k = 0;
  double rescue_deg = 0, initial_cost = 0, initial_prior = 0;
  double final_cost = 0, final_prior = 0, roll_deg = 0, pitch_deg = 0;
  bool eligible = true;
};
struct StepBlockIcpDiagnostic
{
  int raw_roi = 0, band1 = 0, band2 = 0, band4 = 0, band_excluded = 0;
  int rays = 0, edge_only = 0, range_miss = 0, hit = 0, rejected_trials = 0;
  int pre_scale_k = -1, post_scale_k = -1;
  double rescue_deg = 0, max_abs_tilt_deg = 0, support_tilt_deg = 0;
  double margin = 0;
  std::string verdict;
  std::vector<StepBlockHypothesisDiagnostic> hypotheses;
};
struct StepBlockIcpResult
{
  bool valid = false, ambiguous = false, silhouette_active = false;
  double face_xy_ratio = 0;
  double face_scale = 1, edge_scale = 1, face_chi2_dof = 0, edge_chi2_dof = 0;
  double face_residual_std_mm = 0, range_residual_std_mm = 0;
  int adjacent_miss_rows = 0, adjacent_background = 0, n_extent = 0;
  int n_flagged = 0, n_rejected_flagged = 0;
  double extent_scale = 1, extent_chi2_dof = 0;
  Eigen::Vector3d t = Eigen::Vector3d::Zero();
  double roll = 0, pitch = 0, yaw = 0;
  Eigen::Matrix<double, 5, 5> cov = Eigen::Matrix<double, 5, 5>::Identity() * 1e6;
  int rank = 0; double cond = std::numeric_limits<double>::infinity();
  int n_face = 0, n_hit = 0, n_miss = 0, n_edge = 0, iterations = 0;
  double cost = 0, cost_margin = 0, rms_range_mm = 0, us = 0; int k = 0;
  int cost_best_k = 0; bool quadrant_conflict = false;
  std::string verdict = "not run";
  StepBlockIcpDiagnostic diagnostics;
  std::vector<int> hit_idx;
  bool threads_missing = false;   // a solve thread could not be started; the others did its share
  double yaw_posterior_std_deg = 0;
  double cov_legacy_yaw_std_deg = 0, cov_row_yaw_std_deg = 0, cov_col_yaw_std_deg = 0;
  int cov_rows = 0, cov_cols = 0;
  std::array<double, 4> yaw_correlations{};  // roll, pitch, x, y; zero for fixed dimensions.
  std::vector<StepBlockBracketDiagnostic> bracket_diagnostics;
  std::vector<StepBlockFaceDiagnostic> face_diagnostics;
  std::vector<StepBlockYawProfile> yaw_profile;
};

namespace step_icp
{
using Vec5 = Eigen::Matrix<double, 5, 1>;
using Mat5 = Eigen::Matrix<double, 5, 5>;
// Reference azimuth unit for edgeResidual only (one column of a 1024-column scan). Every caller
// rescales by the measured inner/outer ray spacing (bracketSpacingScale), so the effective bracket
// sigma is rho*|angle|/sqrt(12) for any lidar mode (1024x10, 2048x10, ...); no per-mode edit needed.
constexpr double kReferenceColumns = 1024.0;
struct Ray {Eigen::Vector3d p, o, d; double rho; int index = -1, band = 0; bool edge = false;};
inline Ray recoverRay(const Eigen::Vector3d & p, double offset)
{
  const double psi = std::atan2(p.y(), p.x());
  Ray r; r.p = p; r.o = {offset * std::cos(psi), offset * std::sin(psi), 0};
  r.rho = (p - r.o).norm(); r.d = (p - r.o) / r.rho;
  return r;
}
struct ExtentBracket {Ray inner, outer; double side;};
struct Pose
{
  Eigen::Vector3d t;
  Eigen::Matrix3d R;
  std::array<Eigen::Matrix3d, 3> dR;
  Pose(const Vec5 & x, double z)
  {
    t = {x[0], x[1], z};
    const Eigen::Matrix3d rx = Eigen::AngleAxisd(x[2], Eigen::Vector3d::UnitX()).toRotationMatrix();
    const Eigen::Matrix3d ry = Eigen::AngleAxisd(x[3], Eigen::Vector3d::UnitY()).toRotationMatrix();
    const Eigen::Matrix3d rz = Eigen::AngleAxisd(x[4], Eigen::Vector3d::UnitZ()).toRotationMatrix();
    Eigen::Matrix3d sx, sy, sz;
    sx << 0,0,0, 0,0,-1, 0,1,0;
    sy << 0,0,1, 0,0,0, -1,0,0;
    sz << 0,-1,0, 1,0,0, 0,0,0;
    R = rz * ry * rx;
    dR = {rz * ry * rx * sx, rz * ry * sy * rx, rz * sz * ry * rx};
  }
};
// Minimal rotation taking the fixed support normal to the target up axis (no twist/yaw prior).
struct SupportTiltResidual
{
  Eigen::Vector3d residual = Eigen::Vector3d::Zero();
  Eigen::Matrix<double, 3, 5> jacobian = Eigen::Matrix<double, 3, 5>::Zero();
};
inline SupportTiltResidual supportTiltResidual(const Pose & pose, const Eigen::Vector3d & normal)
{
  SupportTiltResidual result;
  const Eigen::Vector3d up = pose.R.col(2), cross = normal.cross(up);
  const double sine = cross.norm(), cosine = normal.dot(up);
  const double angle = std::atan2(sine, cosine);
  // The sphere log is undefined at the antipode; it cannot be a finite-cost candidate.
  if (sine < 1e-8 && cosine < 0) {
    result.residual.setConstant(std::numeric_limits<double>::infinity()); return result;
  }
  const double factor = sine > 1e-8 ? angle / sine : 1;
  result.residual = factor * cross;
  for (int j = 0; j < 3; ++j) {
    const Eigen::Vector3d derivative = pose.dR[j].col(2), dcross = normal.cross(derivative);
    result.jacobian.col(j + 2) = factor * dcross;
    if (sine > 1e-8) {
      const double dsine = cross.dot(dcross) / sine, dcosine = normal.dot(derivative);
      const double dangle = (cosine * dsine - sine * dcosine) / (sine * sine + cosine * cosine);
      result.jacobian.col(j + 2) += cross * (dangle / sine - angle * dsine / (sine * sine));
    }
  }
  return result;
}
inline bool intersect(const Eigen::Vector3d & o, const Eigen::Vector3d & d,
  const Eigen::Vector3d & a, const Eigen::Vector3d & b, const Eigen::Vector3d & c, double & rho)
{
  const Eigen::Vector3d e1 = b - a, e2 = c - a, h = d.cross(e2);
  const double det = e1.dot(h);
  if (std::abs(det) < 1e-12) {return false;}
  const Eigen::Vector3d s = o - a;
  const double u = s.dot(h) / det;
  if (u < -1e-9 || u > 1 + 1e-9) {return false;}
  const Eigen::Vector3d q = s.cross(e1);
  const double v = d.dot(q) / det;
  if (v < -1e-9 || u + v > 1 + 1e-9) {return false;}
  rho = e2.dot(q) / det;
  return rho > 0;
}
// Cache the triangle barycentric basis once per frame, rather than rebuilding
// edge cross products for every ray at every LM evaluation.
struct FitTriangle {int index; Eigen::Vector3d a, normal, u, v;};
inline std::vector<FitTriangle> prepareTriangles(const TriMesh & mesh, const std::vector<int> & faces)
{
  std::vector<FitTriangle> triangles; triangles.reserve(faces.size());
  for (int i : faces) {
    const Eigen::Vector3d e1 = mesh.b[i] - mesh.a[i], e2 = mesh.c[i] - mesh.a[i];
    const Eigen::Vector3d n = e1.cross(e2);
    if (n.squaredNorm() == 0) {continue;}
    triangles.push_back({i, mesh.a[i], n, e2.cross(n) / n.squaredNorm(), n.cross(e1) / n.squaredNorm()});
  }
  return triangles;
}
inline bool intersectPrepared(const Eigen::Vector3d & o, const Eigen::Vector3d & d,
  const FitTriangle & triangle, double & rho)
{
  const double denominator = triangle.normal.dot(d);
  if (std::abs(denominator) < 1e-12) {return false;}
  rho = triangle.normal.dot(triangle.a - o) / denominator;
  if (rho <= 0) {return false;}
  const Eigen::Vector3d q = o + rho * d - triangle.a;
  const double u = triangle.u.dot(q), v = triangle.v.dot(q);
  return u >= -1e-9 && u <= 1 + 1e-9 && v >= -1e-9 && u + v <= 1 + 1e-9;
}
// Range-noise term of the face residual variance: sigma_r^2 cos^2 alpha becomes
// sigma_r^2 |cos alpha|^(2-2k) under sigma_r(alpha) = sigma_r / |cos alpha|^k.
inline double rangeVariance(double cos_alpha, const StepBlockIcpParams & p)
{
  const double s2 = p.sigma_r * p.sigma_r;
  if (p.sigma_r_incidence_exp == 0) {return s2 * cos_alpha * cos_alpha;}
  return s2 * std::pow(std::max(std::abs(cos_alpha), 0.05), 2 - 2 * p.sigma_r_incidence_exp);
}
inline double rangeVarianceSlope(double cos_alpha, const StepBlockIcpParams & p)  // d/d cos_alpha
{
  const double s2 = p.sigma_r * p.sigma_r, k = p.sigma_r_incidence_exp;
  if (k == 0) {return 2 * s2 * cos_alpha;}
  if (std::abs(cos_alpha) < 0.05) {return 0;}
  return s2 * (2 - 2 * k) * std::pow(std::abs(cos_alpha), 1 - 2 * k) * (cos_alpha < 0 ? -1 : 1);
}
inline double variance(const Ray & ray, const Eigen::Vector3d & n, const StepBlockIcpParams & p)
{
  const double a = n.dot(ray.d), angular = ray.rho * p.angular_floor_deg * M_PI / 180;
  return rangeVariance(a, p) + angular * angular * (1 - a * a) +
         p.surface_floor * p.surface_floor;
}
// Differentiate the current face plane and its pose-dependent variance, holding the
// discrete face assignment fixed. Ray intersection is used for finite-face gating.
inline double grazingSigmaScale(double cos_alpha, const StepBlockIcpParams & p)
{
  if (p.grazing_soft_deg <= 0) {return 1.0;}
  const double alpha_deg = std::acos(std::min(1.0, std::abs(cos_alpha))) * 180 / M_PI;
  return 1.0 + p.grazing_soft_gain * std::max(0.0, alpha_deg - p.grazing_soft_deg) / 15.0;
}
inline double faceResidual(const Ray & ray, const Pose & pose, const Eigen::Vector3d & a,
  const Eigen::Vector3d & normal, const StepBlockIcpParams & p, Vec5 * jac = nullptr, double edge_sigma = 1)
{
  const Eigen::Vector3d n = pose.R * normal;
  const double e = n.dot(ray.p - pose.t) - normal.dot(a);
  const double soft = p.edge_weight_L > 0 ? edge_sigma : grazingSigmaScale(n.dot(ray.d), p);
  const double var = variance(ray, n, p), sd = std::sqrt(var);
  if (jac) {
    *jac = Vec5::Zero(); (*jac)[0] = -n.x() / sd; (*jac)[1] = -n.y() / sd;
    const double angular = ray.rho * p.angular_floor_deg * M_PI / 180;
    for (int j = 0; j < 3; ++j) {
      const Eigen::Vector3d dn = pose.dR[j] * normal;
      const double nd = n.dot(ray.d), dnd = dn.dot(ray.d);
      const double dv = p.sigma_r_incidence_exp == 0 ?
        2 * (p.sigma_r * p.sigma_r - angular * angular) * nd * dnd :
        (rangeVarianceSlope(nd, p) - 2 * angular * angular * nd) * dnd;
      (*jac)[j + 2] = dn.dot(ray.p - pose.t) / sd - e * dv / (2 * var * sd);
    }
    if (soft != 1.0) {*jac /= soft;}
  }
  return soft != 1.0 ? e / sd / soft : e / sd;
}
inline double edgeResidual(const Ray & ray, const Pose & pose, const Eigen::Vector2d & edge,
  Vec5 * jac = nullptr)
{
  const Eigen::Vector3d anchor(edge.x(), edge.y(), 0), v = pose.R.col(2);
  const Eigen::Vector3d b = pose.R * anchor + pose.t;
  const double s = (ray.p.z() - b.z()) / v.z();
  const Eigen::Vector3d q = b + s * v;
  Eigen::Vector2d normal(-ray.d.y(), ray.d.x()); normal.normalize();
  const double sd = ray.rho * (2 * M_PI / kReferenceColumns) / std::sqrt(12.0);
  if (jac) {
    *jac = Vec5::Zero(); (*jac)[0] = normal.x() / sd; (*jac)[1] = normal.y() / sd;
    for (int j = 0; j < 3; ++j) {
      const Eigen::Vector3d db = pose.dR[j] * anchor, dv = pose.dR[j].col(2);
      const double ds = -(db.z() + s * dv.z()) / v.z();
      (*jac)[j + 2] = normal.dot((db + s * dv + ds * v).head<2>()) / sd;
    }
  }
  return normal.dot((q - ray.o).head<2>()) / sd;
}
// Signed azimuth between the bracket's inner and outer rays, and the factor that converts an
// edgeResidual (reference-column units) into units of the measured spacing: sigma = rho*|angle|/sqrt(12).
inline double bracketAngle(const ExtentBracket & bracket)
{
  return std::remainder(std::atan2(bracket.outer.d.y(), bracket.outer.d.x()) -
    std::atan2(bracket.inner.d.y(), bracket.inner.d.x()), 2 * M_PI);
}
inline double bracketSpacingScale(const ExtentBracket & bracket)
{
  return (2 * M_PI / kReferenceColumns) / std::abs(bracketAngle(bracket));
}
// An interval penalizes only edges outside the observed target/background rays.
inline double extentResidual(const ExtentBracket & bracket, const Pose & pose,
  const Eigen::Vector2d & edge, bool outer, Vec5 * jac = nullptr)
{
  Vec5 derivative;
  const double sign = outer ? bracket.side : -bracket.side, scale = bracketSpacingScale(bracket);
  const double residual = sign * scale * edgeResidual(outer ? bracket.outer : bracket.inner, pose, edge, &derivative);
  if (jac) {*jac = residual > 0 ? (sign * scale * derivative).eval() : Vec5::Zero().eval();}
  return std::max(0.0, residual);
}
// Uniform edge location between the target/background rays: midpoint and width/sqrt(12).
inline double bracketResidual(const ExtentBracket & bracket, const Pose & pose,
  const Eigen::Vector2d & edge, Vec5 * jac = nullptr)
{
  const double angle = bracketAngle(bracket);
  const Eigen::AngleAxisd rotation(angle / 2, Eigen::Vector3d::UnitZ());
  Ray middle = bracket.inner;
  middle.o = rotation * middle.o; middle.d = rotation * middle.d;
  middle.p = middle.o + middle.rho * middle.d;
  const double scale = bracketSpacingScale(bracket);
  const double residual = edgeResidual(middle, pose, edge, jac) * scale;
  if (jac) {*jac *= scale;}
  return residual;
}
inline std::vector<ExtentBracket> extentBrackets(const OrganizedCloud & cloud,
  const std::vector<Ray> & targets, double depth)
{
  std::vector<ExtentBracket> brackets;
  if (cloud.width < 2 || cloud.height < 2 || targets.empty()) {return brackets;}
  std::vector<double> ranges;
  for (const auto & ray : targets) {ranges.push_back(ray.p.head<2>().norm());}
  // Detector anchor-front is not exported; use the target-only front percentile, never tape.
  const double front = stepBlockPercentile(ranges, .05);
  for (const auto & ray : targets) {
    const int row = ray.index / cloud.width, col = ray.index % cloud.width;
    const double az = std::atan2(ray.d.y(), ray.d.x());
    for (int step : {-1, 1}) {
      const int neighbor = row * cloud.width + (col + step + cloud.width) % cloud.width;
      if (std::any_of(targets.begin(), targets.end(), [&](const Ray & other) {
          return other.index == neighbor;
        })) {continue;}
      if (neighbor < 0 || static_cast<std::size_t>(neighbor) >= cloud.valid.size()) {continue;}
      Ray outside;
      if (cloud.valid[neighbor]) {
        const Eigen::Vector3d point(cloud.x[neighbor], cloud.y[neighbor], cloud.z[neighbor]);
        if (point.head<2>().norm() <= front + depth) {continue;}
        outside = recoverRay(point, ray.o.head<2>().norm());
      } else {
        // Recover scan direction from a nearby valid column before synthesizing the missing ray.
        double increment = 0;
        for (int offset : {-1, 1, -2, 2}) {
          const int nearby = row * cloud.width + (col + offset + cloud.width) % cloud.width;
          if (!cloud.valid[nearby]) {continue;}
          const double other_az = std::atan2(cloud.y[nearby], cloud.x[nearby]);
          const double delta = std::remainder(other_az - az, 2 * M_PI) / offset;
          if (std::abs(delta) > 1e-6) {increment = std::copysign(2 * M_PI / cloud.width, delta); break;}
        }
        if (increment == 0) {continue;}
        const Eigen::AngleAxisd rotation(step * increment, Eigen::Vector3d::UnitZ());
        outside.o = rotation * ray.o; outside.d = rotation * ray.d;
      }
      outside.rho = ray.rho; outside.p = outside.o + outside.rho * outside.d;
      outside.band = ray.band; outside.index = neighbor;
      const double delta = std::remainder(std::atan2(outside.d.y(), outside.d.x()) - az, 2 * M_PI);
      if (std::abs(delta) < 1e-6 || std::abs(delta) > 3 * 2 * M_PI / cloud.width) {continue;}
      const double side = std::copysign(1.0, delta);
      // Only silhouette extrema of a row/band, not an internal gap between faces.
      const bool outermost = std::none_of(targets.begin(), targets.end(), [&](const Ray & other) {
          return other.band == ray.band && other.index / cloud.width == row &&
            side * std::remainder(std::atan2(other.d.y(), other.d.x()) - az, 2 * M_PI) > 1e-6;
        });
      if (outermost && std::none_of(brackets.begin(), brackets.end(), [&](const ExtentBracket & b) {
          return b.inner.index == ray.index && b.outer.index == outside.index;
        })) {brackets.push_back({ray, outside, side});}
    }
  }
  return brackets;
}
inline int boxId(const TriMesh & mesh, int i)
{return std::min({mesh.a[i].z(), mesh.b[i].z(), mesh.c[i].z()}) < 0.1499 ? 0 : 1;}
inline std::array<std::vector<Eigen::Vector2d>, 2> modelEdges(const TriMesh & mesh, const std::vector<int> & faces)
{
  std::array<std::vector<Eigen::Vector2d>, 2> edges;
  for (int i : faces) {
    auto & box = edges[boxId(mesh, i)];
    for (const auto & vertex : {mesh.a[i], mesh.b[i], mesh.c[i]}) {
      const Eigen::Vector2d xy = vertex.head<2>();
      if (std::none_of(box.begin(), box.end(), [&](const auto & e) {return (e - xy).norm() < 1e-7;})) {
        box.push_back(xy);
      }
    }
  }
  return edges;
}
// Triangle diagonals are not physical edges. Keep parallel, offset planes distinct.
inline std::vector<int> physicalFaceIds(const TriMesh & mesh, const std::vector<int> & faces)
{
  std::vector<int> ids(mesh.a.size(), -1);
  for (int i : faces) {
    ids[i] = i;
    for (int other : faces) {
      if (other >= i) {continue;}
      if (boxId(mesh, i) == boxId(mesh, other) &&
        (mesh.n[i] - mesh.n[other]).norm() < 1e-5 &&
        std::abs(mesh.n[i].dot(mesh.a[i] - mesh.a[other])) < 1e-6)
      {ids[i] = std::min(ids[i], other);}
    }
  }
  return ids;
}
struct EdgeWeight
{
  int triangle = -1, face_id = -1;
  bool ignored = false, hit = false;
  double alpha_deg = 0, d_sil = std::numeric_limits<double>::infinity();
  double d_cor = std::numeric_limits<double>::infinity();
  double d_row = std::numeric_limits<double>::infinity(), s = 1;
};
inline double edgeSigmaScale(const EdgeWeight & w, const StepBlockIcpParams & p)
{
  if (p.edge_weight_L <= 0) {return 1;}
  const double f = std::clamp((w.alpha_deg - p.edge_alpha0_deg) / 15.0, 0.0, 1.0);
  const auto g = [&](double d) {return std::max(0.0, 1 - d / p.edge_weight_L);};
  const double row = p.edge_L_row > 0 ? std::max(0.0, 1 - w.d_row / p.edge_L_row) : 0;
  return 1 + f * (p.edge_lambda_sil * g(w.d_sil) + p.edge_lambda_cor * g(w.d_cor)) +
         p.edge_lambda_row * row;
}
// Raw CAD intersections, including excluded pixels and range-gate failures, define edge
// topology. The accepted face correspondence and sigma are frozen together for LM trials.
inline std::vector<EdgeWeight> edgeWeights(const OrganizedCloud & cloud,
  const std::vector<Ray> & rays, const TriMesh & mesh, const std::vector<FitTriangle> & triangles,
  const std::vector<int> & physical_ids, const Pose & pose, const StepBlockIcpParams & p)
{
  const int count = static_cast<int>(rays.size());
  std::vector<EdgeWeight> weights(count);
  if (cloud.width < 2 || cloud.height < 1 || rays.empty()) {return weights;}
  std::unordered_map<int, int> lookup;
  lookup.reserve(rays.size() * 2);
  struct Extrema {double lo = 1e30, hi = -1e30;};
  std::unordered_map<int, Extrema> extrema;
  const double origin = std::atan2(rays.front().d.y(), rays.front().d.x());
  std::vector<double> az(count);
  for (int j = 0; j < count; ++j) {
    const auto & ray = rays[j]; auto & w = weights[j];
    lookup.emplace(ray.index, j);
    az[j] = std::remainder(std::atan2(ray.d.y(), ray.d.x()) - origin, 2 * M_PI);
    auto & span = extrema[(ray.index / cloud.width) * 3 + ray.band];
    span.lo = std::min(span.lo, az[j]); span.hi = std::max(span.hi, az[j]);
    const Eigen::Vector3d o = pose.R.transpose() * (ray.o - pose.t), d = pose.R.transpose() * ray.d;
    double nearest = std::numeric_limits<double>::infinity();
    for (const auto & triangle : triangles) {
      if (mesh.n[triangle.index].dot(d) >= 0) {continue;}
      double rho;
      if (intersectPrepared(o, d, triangle, rho) && rho < nearest) {
        nearest = rho; w.triangle = triangle.index;
      }
    }
    if (w.triangle < 0) {continue;}
    w.face_id = physical_ids[w.triangle];
    const double cosine = std::abs(mesh.n[w.triangle].dot(d));
    w.alpha_deg = std::acos(std::min(1.0, cosine)) * 180 / M_PI;
    const bool in_range = std::abs(nearest - ray.rho) < p.gate_range;
    w.ignored = in_range && p.max_incidence_deg > 0 &&
      cosine < std::cos(p.max_incidence_deg * M_PI / 180);
    w.hit = in_range && cosine >= .1 && !w.ignored;
  }
  const auto find = [&](int index, int band) {
      const auto it = lookup.find(index);
      return it != lookup.end() && rays[it->second].band == band ? it->second : -1;
    };
  const auto valid = [&](int index) {
      return index >= 0 && index < static_cast<int>(cloud.valid.size()) && cloud.valid[index];
    };
  std::vector<std::array<int, 2>> horizontal(count, {-1, -1}), vertical(count, {-1, -1});
  for (int j = 0; j < count; ++j) {
    const auto & ray = rays[j]; auto & w = weights[j];
    const int row = ray.index / cloud.width, col = ray.index % cloud.width;
    const auto span = extrema.at(row * 3 + ray.band);
    for (int side = 0; side < 2; ++side) {
      const int step = side == 0 ? -1 : 1;
      const int index = row * cloud.width + (col + step + cloud.width) % cloud.width;
      int other = find(index, ray.band);
      // Bridge one internal invalid sample; it is missing evidence, not a silhouette.
      if (other < 0 && !valid(index)) {
        other = find(row * cloud.width + (col + 2 * step + cloud.width) % cloud.width, ray.band);
      }
      horizontal[j][side] = other;
      if (other >= 0) {
        const auto & v = weights[other];
        if (w.face_id >= 0 && v.face_id >= 0 && w.face_id != v.face_id &&
          mesh.n[w.triangle].dot(mesh.n[v.triangle]) < .999 &&
          std::abs(std::remainder(az[other] - az[j], 2 * M_PI)) < 1.5 * 2 * M_PI / cloud.width &&
          mesh.n[w.triangle].dot(mesh.a[v.triangle] - mesh.a[w.triangle]) <= 1e-6 &&
          mesh.n[v.triangle].dot(mesh.a[w.triangle] - mesh.a[v.triangle]) <= 1e-6)
        {w.d_cor = 0;}
      } else {
        // Only row/band extrema with observed background or missing returns seed silhouettes.
        // A valid ROI neighbor of similar range (including a failed CAD gate) never does.
        const bool endpoint = std::abs(az[j] - span.lo) < 1e-9 || std::abs(az[j] - span.hi) < 1e-9;
        const int beyond = row * cloud.width + (col + 2 * step + cloud.width) % cloud.width;
        // The raw return beyond a one-pixel hole may be outside the cropped ROI.
        // Its matching height/range still proves the hole is not an outer silhouette.
        const bool internal_hole = !valid(index) && valid(beyond) &&
          std::abs(cloud.z[beyond] - ray.p.z()) < p.gate_range &&
          std::abs(Eigen::Vector3d(cloud.x[beyond], cloud.y[beyond], cloud.z[beyond]).norm() - ray.p.norm()) < p.gate_range;
        if (endpoint && !internal_hole && (!valid(index) ||
          Eigen::Vector3d(cloud.x[index], cloud.y[index], cloud.z[index]).norm() - ray.p.norm() > p.gate_range))
        {w.d_sil = 0;}
      }
      const int adjacent_row = row + step;
      if (adjacent_row < 0 || adjacent_row >= cloud.height) {continue;}
      const int above = adjacent_row * cloud.width + col;
      vertical[j][side] = find(above, ray.band);
      // Use physical z bands, not trimmed ROI membership or pose-dependent face ids.
      // The STL base begins at z=.05; shared horizontal planes count as boundaries.
      const double relative_z = valid(above) ? cloud.z[above] - pose.t.z() - .05 : 0;
      const int band = relative_z > 1e-5 && relative_z < p.bands.low_h - 1e-5 ? 1 :
        relative_z > p.bands.low_h + 1e-5 && relative_z < p.bands.low_h + p.bands.up_h - 1e-5 ? 2 : 0;
      if (!valid(above) || band != ray.band ||
        std::abs(Eigen::Vector3d(cloud.x[above], cloud.y[above], cloud.z[above]).norm() - ray.p.norm()) > p.gate_range)
      {w.d_row = 0;}
    }
  }
  // Each connected row/column chain is swept in both directions. A wrapped full row
  // needs two laps; every ray is visited a constant number of times (expected O(ROI)).
  const auto propagate = [&](const std::vector<std::array<int, 2>> & links, bool row_distance) {
      std::vector<uint8_t> seen(count, 0);
      const auto sweep = [&](int start) {
          std::vector<int> chain;
          int j = start;
          while (j >= 0 && !seen[j]) {seen[j] = 1; chain.push_back(j); j = links[j][1];}
          const bool cycle = j == start;
          for (int direction : {1, -1}) {
            double sil = std::numeric_limits<double>::infinity(), cor = sil, ring = sil;
            int previous = -1;
            const int n = static_cast<int>(chain.size());
            for (int t = 0; t < n * (cycle ? 2 : 1); ++t) {
              const int current = chain[direction > 0 ? t % n : n - 1 - t % n];
              double distance = 0;
              if (previous >= 0) {
                distance = row_distance ? 1.0 :
                  std::abs(std::remainder(az[current] - az[previous], 2 * M_PI)) / (2 * M_PI / 2048);
              }
              auto & w = weights[current];
              if (row_distance) {ring = std::min(w.d_row, ring + distance); w.d_row = ring;}
              else {
                sil = std::min(w.d_sil, sil + distance); w.d_sil = sil;
                cor = std::min(w.d_cor, cor + distance); w.d_cor = cor;
              }
              previous = current;
            }
          }
        };
      for (int j = 0; j < count; ++j) {if (!seen[j] && links[j][0] < 0) {sweep(j);}}
      for (int j = 0; j < count; ++j) {if (!seen[j]) {sweep(j);}}
    };
  propagate(horizontal, false); propagate(vertical, true);
  for (auto & w : weights) {w.s = edgeSigmaScale(w, p);}
  return weights;
}
inline double huber(double u, double delta)
{const double a = std::abs(u); return a <= delta ? u * u : 2 * delta * a - delta * delta;}
// Collected only at the final pose; never enters the optimizer or tilt recursion.
struct CovarianceScores
{
  struct Block {Vec5 score = Vec5::Zero(); Mat5 information = Mat5::Zero();};
  std::map<int, Block> rows, cols;
  Mat5 independent = Mat5::Zero();
  void add(int index, int width, double u, const Vec5 & j, double weight)
  {
    const Vec5 score = weight * u * j;
    const Mat5 h = weight * j * j.transpose();
    for (Block * block : {&rows[index / width], &cols[index % width]}) {
      block->score += score; block->information += h;
    }
    independent.noalias() += score * score.transpose();
  }
};
struct Evaluation
{
  Mat5 H = Mat5::Zero(), face_H = Mat5::Zero(); Vec5 g = Vec5::Zero();
  double cost = 0, chi2 = 0, face_chi2 = 0, extent_chi2 = 0, range2 = 0, range_sum = 0;
  double face_residual_sum = 0, face_residual2 = 0;
  int hits = 0, misses = 0, edges = 0, faces = 0, extents = 0;
  std::vector<int> hit_idx, hit_faces, miss_idx;
};
inline Evaluation evaluate(const std::vector<Ray> & rays, const TriMesh & mesh,
  const std::vector<int> & faces, const std::array<std::vector<Eigen::Vector2d>, 2> & edges,
  const Vec5 & x, double z, const StepBlockIcpParams & p,
  double face_scale = 1, double bracket_scale = 1,
  const std::vector<ExtentBracket> * brackets = nullptr,
  const std::vector<FitTriangle> * prepared = nullptr,
  std::vector<StepBlockBracketDiagnostic> * diagnostics = nullptr,
  const OrganizedCloud * diagnostic_cloud = nullptr,
  const std::vector<EdgeWeight> * edge_weights = nullptr,
  CovarianceScores * covariance_scores = nullptr, int width = 0)
{
  Evaluation out; const Pose pose(x, z);
  out.hit_idx.reserve(rays.size()); out.hit_faces.reserve(rays.size());
  out.miss_idx.reserve(rays.size());
  const auto local_triangles = prepared ? std::vector<FitTriangle>{} : prepareTriangles(mesh, faces);
  const auto & triangles = prepared ? *prepared : local_triangles;
  std::vector<int> seen;
  auto accumulate = [&](double u, const Vec5 & j, int group, int index) {
      const double w = group != 0 || std::abs(u) <= p.huber_delta ? 1 : p.huber_delta / std::abs(u);
      const double scale = group == 0 ? face_scale : bracket_scale;
      out.cost += (group == 0 ? huber(u, p.huber_delta) : u * u) / scale; out.chi2 += w * u * u / scale;
      (group == 0 ? out.face_chi2 : out.extent_chi2) += w * u * u;
      const Mat5 information = w * j * j.transpose();
      out.H.noalias() += information / scale; out.g.noalias() += (w / scale) * u * j;
      if (group == 0) {out.face_H += information;}
      if (covariance_scores && width > 0) {covariance_scores->add(index, width, u, j, w / scale);}
    };
  for (std::size_t ray_id = 0; ray_id < rays.size(); ++ray_id) {
    const auto & ray = rays[ray_id];
    Vec5 j;
    if (ray.edge) {continue;}
    const Eigen::Vector3d o = pose.R.transpose() * (ray.o - pose.t), d = pose.R.transpose() * ray.d;
    double nearest = std::numeric_limits<double>::infinity(); int hit = -1;
    const EdgeWeight * fixed = edge_weights ? &(*edge_weights)[ray_id] : nullptr;
    if (fixed) {
      if (fixed->ignored) {continue;}
      if (fixed->hit) {
        hit = fixed->triangle;
        nearest = mesh.n[hit].dot(mesh.a[hit] - o) / mesh.n[hit].dot(d);
      }
    } else {
      for (const auto & triangle : triangles) {
        const int i = triangle.index;
        if (mesh.n[i].dot(d) >= 0) {continue;}
        double rho;
        if (intersectPrepared(o, d, triangle, rho) && rho < nearest) {
          nearest = rho; hit = i;
        }
      }
    }
    if (!fixed && p.max_incidence_deg > 0 && hit >= 0 && std::abs(nearest - ray.rho) < p.gate_range &&
      std::abs(mesh.n[hit].dot(d)) < std::cos(p.max_incidence_deg * M_PI / 180))
    {
      continue;  // grazing face point: excluded from the fit, not penalised as a miss
    }
    if (hit < 0 || (!fixed && (std::abs(nearest - ray.rho) >= p.gate_range || std::abs(mesh.n[hit].dot(d)) < 0.1))) {
      ++out.misses; out.miss_idx.push_back(ray.index); out.cost += huber(3 * p.huber_delta, p.huber_delta) / face_scale; continue;
    }
    const double u = faceResidual(ray, pose, mesh.a[hit], mesh.n[hit], p, &j, fixed ? fixed->s : 1);
    accumulate(u, j, false, ray.index);
    ++out.hits; out.hit_idx.push_back(ray.index); out.hit_faces.push_back(hit);
    const double raw_residual = (ray.rho - nearest) * mesh.n[hit].dot(d);
    out.face_residual_sum += raw_residual; out.face_residual2 += raw_residual * raw_residual;
    out.range_sum += ray.rho - nearest;
    out.range2 += std::pow(nearest - ray.rho, 2);
    // Count physical coplanar faces, not the triangulation diagonal.
    if (std::none_of(seen.begin(), seen.end(), [&](int other) {
        return boxId(mesh, hit) == boxId(mesh, other) && mesh.n[hit].dot(mesh.n[other]) > 0.999;
      })) {seen.push_back(hit);}
  }
  if (brackets && (p.extent_enable || p.silhouette_enable)) {
    for (const auto & bracket : *brackets) {
      if (!p.extent_enable && !(p.silhouette_enable && bracket.inner.edge)) {continue;}
      const auto & box = edges[bracket.inner.band - 1];
      int chosen = -1; double extreme = -std::numeric_limits<double>::infinity();
      const double az = std::atan2(bracket.inner.d.y(), bracket.inner.d.x());
      for (std::size_t i = 0; i < box.size(); ++i) {
        const Eigen::Vector3d b = pose.R * Eigen::Vector3d(box[i].x(), box[i].y(), 0) + pose.t;
        const Eigen::Vector3d q = b + pose.R.col(2) * ((bracket.inner.p.z() - b.z()) / pose.R(2, 2));
        const double angle = bracket.side * std::remainder(std::atan2(q.y() - bracket.inner.o.y(), q.x() - bracket.inner.o.x()) - az, 2 * M_PI);
        if (angle > extreme) {extreme = angle; chosen = static_cast<int>(i);}
      }
      if (chosen < 0) {continue;}
      if (bracket.inner.edge && p.silhouette_enable) {++out.edges;}
      Vec5 midpoint_j;
      const double midpoint_u = bracketResidual(bracket, pose, box[chosen], &midpoint_j);
      accumulate(midpoint_u, midpoint_j, 2, bracket.inner.index); ++out.extents;
      if (diagnostics && diagnostic_cloud) {
        const double angle = std::abs(std::remainder(
          std::atan2(bracket.outer.d.y(), bracket.outer.d.x()) - az, 2 * M_PI));
        const double sigma_mm = 1000 * bracket.inner.rho * angle / std::sqrt(12.0);
        diagnostics->push_back({bracket.inner.index / diagnostic_cloud->width,
          bracket.inner.band, static_cast<int>(bracket.side), chosen,
          diagnostic_cloud->valid[bracket.outer.index] != 0, midpoint_u * sigma_mm, sigma_mm});
      }
      if (!p.bracket_hinge_penalty) {continue;}
      for (bool outer : {false, true}) {
        Vec5 j; const double u = extentResidual(bracket, pose, box[chosen], outer, &j);
        accumulate(u, j, 2, bracket.inner.index); ++out.extents;
      }
    }
  }
  out.faces = static_cast<int>(seen.size());
  return out;
}
inline Eigen::Matrix3d planarInformation(const Mat5 & h)
{
  Eigen::Matrix3d planar;
  const std::array<int, 3> indices{0, 1, 4};
  for (int i = 0; i < 3; ++i) {for (int j = 0; j < 3; ++j) {planar(i, j) = h(indices[i], indices[j]);}}
  return planar;
}
inline Mat5 posteriorCovariance(const Mat5 & measurement, const Eigen::Matrix2d & prior_info,
  double scale, bool frozen)
{
  Mat5 h = measurement / scale;
  h.block<2, 2>(2, 2) += prior_info;
  if (frozen) {
    h.middleRows<2>(2).setZero(); h.middleCols<2>(2).setZero();
    h.block<2, 2>(2, 2).setIdentity();
  }
  Eigen::SelfAdjointEigenSolver<Mat5> post(h);
  Vec5 inv;
  for (int i = 0; i < 5; ++i) {inv[i] = post.eigenvalues()[i] > 1e-8 ? 1 / post.eigenvalues()[i] : 1e6;}
  Mat5 cov = post.eigenvectors() * inv.asDiagonal() * post.eigenvectors().transpose();
  if (frozen) {cov.middleRows<2>(2).setZero(); cov.middleCols<2>(2).setZero();}
  return cov;
}
// Cluster scores are mapped through the full posterior, retaining translation/tilt
// coupling. Linearized leave-block refits and (G-1)/G form a delete-block jackknife.
inline Mat5 clusterMeat(const std::map<int, CovarianceScores::Block> & blocks,
  const Mat5 & nominal)
{
  Mat5 meat = Mat5::Zero();
  if (blocks.size() < 2) {return meat;}
  std::vector<Vec5> adjusted;
  Vec5 mean = Vec5::Zero();
  for (const auto & entry : blocks) {
    const Mat5 remaining = Mat5::Identity() - entry.second.information * nominal;
    adjusted.push_back(remaining.fullPivLu().solve(entry.second.score));
    mean += adjusted.back();
  }
  mean /= blocks.size();
  for (const auto & value : adjusted) {
    const Vec5 score = value - mean;
    meat.noalias() += score * score.transpose();
  }
  return meat * (double(blocks.size() - 1) / blocks.size());
}
// Bound in nominal-posterior units, rather than mixing metre/radian eigenvalues.
// The nominal posterior remains the small-sample shrinkage target: no direction
// is assigned less uncertainty on the strength of only a few observed rows.
inline Mat5 clusterCovariance(const Mat5 & nominal, const Mat5 & excess)
{
  Eigen::SelfAdjointEigenSolver<Mat5> root(nominal);
  const Mat5 square_root = root.eigenvectors() *
    root.eigenvalues().cwiseMax(0).cwiseSqrt().asDiagonal() * root.eigenvectors().transpose();
  const Mat5 standardized = square_root * excess * square_root;
  Eigen::SelfAdjointEigenSolver<Mat5> eigen(0.5 * (standardized + standardized.transpose()));
  const Mat5 positive = eigen.eigenvectors() * eigen.eigenvalues().cwiseMax(0).asDiagonal() *
    eigen.eigenvectors().transpose();
  const Mat5 result = nominal + square_root * positive * square_root;
  return 0.5 * (result + result.transpose());
}

// job(0..n-1), each once, on up to `threads` threads including the caller. The threads live for this call only, so
// none is left to idle or spin between scans; starting them costs far less than one solve. Every started thread is
// joined before this returns or throws (the exception of the lowest job, as a serial loop would).
// False: not all threads could be started; the rest, at least the caller, ran all jobs.
template<class Job>
bool parallelFor(int n, int threads, const Job & job)
{
  std::atomic<int> next{0};
  std::vector<std::exception_ptr> errors(n);
  const auto work = [&]() {
      for (int i = next++; i < n; i = next++) {
        try {job(i);} catch (...) {errors[i] = std::current_exception();}
      }
    };
  std::vector<std::thread> helpers;
  helpers.reserve(n);
  bool all_started = true;
  try {
    for (int t = 1; t < std::min(threads, n); ++t) {helpers.emplace_back(work);}
  } catch (const std::exception &) {all_started = false;}
  work();
  for (auto & helper : helpers) {helper.join();}
  for (const auto & error : errors) {if (error) {std::rethrow_exception(error);}}
  return all_started;
}
}  // namespace step_icp

inline StepBlockIcpResult icpStepBlock(const OrganizedCloud & cloud, const StepBlockResult & detection,
  const TriMesh & mesh, const std::vector<int> & faces, const StepBlockIcpParams & p,
  TiltPrior & tilt, const double * prev_yaw = nullptr)
{
  using namespace step_icp;
  const auto start = std::chrono::steady_clock::now();
  StepBlockIcpResult result;
  if (p.tilt_mode != "estimate" && p.tilt_mode != "frozen") {
    throw std::invalid_argument("tilt_mode must be estimate or frozen");
  }
  if (p.bracket_gate_mode != "off" && p.bracket_gate_mode != "auto") {
    throw std::invalid_argument("bracket_gate_mode must be off or auto");
  }
  if (p.support_tilt_enable && (!std::isfinite(p.support_tilt_roll_deg) ||
    !std::isfinite(p.support_tilt_pitch_deg) || !std::isfinite(p.support_tilt_std_deg) ||
    p.support_tilt_std_deg <= 0 || !std::isfinite(p.support_tilt_limit_deg) ||
    p.support_tilt_limit_deg <= 0 || p.support_tilt_limit_deg > 180)) {
    throw std::invalid_argument("invalid support tilt parameters");
  }
  if (p.quadrant_mode != "detector" && p.quadrant_mode != "cost") {
    throw std::invalid_argument("quadrant_mode must be detector or cost");
  }
  // A facing read off the matte strip is not open to the cost vote.
  const bool detector_quadrant = p.quadrant_mode == "detector" || detection.label_from_gap;
  const bool frozen = p.tilt_mode == "frozen";
  const Eigen::Vector2d prior_mean = frozen ? Eigen::Vector2d::Zero().eval() : tilt.mean;
  if (!detection.valid || faces.empty()) {result.verdict = "invalid detector or mesh"; return result;}
  std::vector<Ray> rays;
  auto & diagnostic = result.diagnostics;
  if (p.collect_diagnostics) {diagnostic.raw_roi = static_cast<int>(detection.roi_idx.size());}
  for (std::size_t j = 0; j < detection.roi_idx.size(); ++j) {
    int band = detection.roi_band[j];
    if (p.collect_diagnostics) {
      if (band == 1) {++diagnostic.band1;}
      else if (band == 2) {++diagnostic.band2;}
      else if (band == 4) {++diagnostic.band4;}
      else {++diagnostic.band_excluded;}
    }
    if (band != 1 && band != 2 && band != 4) {continue;}
    const int i = detection.roi_idx[j];
    if (i < 0 || static_cast<std::size_t>(i) >= cloud.valid.size() || !cloud.valid[i]) {continue;}
    if (band == 4) {
      const double z = cloud.z[i] - detection.zbase;
      band = z >= p.bands.trim && z < p.bands.low_h - p.bands.trim ? 1 :
        z >= p.bands.low_h + p.bands.trim && z <= p.bands.low_h + p.bands.up_h - 0.005 ? 2 : 0;
      if (band == 0 || detection.roi_edge[j] != 1) {continue;}
    }
    Ray ray = recoverRay({cloud.x[i], cloud.y[i], cloud.z[i]}, p.beam_origin_offset);
    if (!ray.d.allFinite() || ray.rho <= 0) {continue;}
    ray.index = i; ray.band = band; ray.edge = detection.roi_edge[j] == 1;
    rays.push_back(ray);
  }
  const auto brackets = extentBrackets(cloud, rays, p.bands.roi_range_depth);
  result.adjacent_background = static_cast<int>(brackets.size());
  for (const auto & ray : rays) {
    if (!ray.edge) {continue;}
    ++result.n_flagged;
    if (std::none_of(brackets.begin(), brackets.end(), [&](const ExtentBracket & bracket) {
        return bracket.inner.index == ray.index;
      })) {++result.n_rejected_flagged;}
  }
  const auto edges = modelEdges(mesh, faces);
  const auto triangles = prepareTriangles(mesh, faces);
  const double z = detection.zbase - 0.05;
  const auto physical_ids = p.edge_weight_L > 0 || p.collect_diagnostics ?
    physicalFaceIds(mesh, faces) : std::vector<int>{};
  const auto weights_at = [&](const Vec5 & x) {
      return p.edge_weight_L > 0 ? edgeWeights(cloud, rays, mesh, triangles, physical_ids, Pose(x, z), p) :
             std::vector<EdgeWeight>{};
    };
  const auto weights_ptr = [&](const std::vector<EdgeWeight> & weights) {
      return p.edge_weight_L > 0 ? &weights : nullptr;
    };
  const Eigen::Matrix2d predicted = tilt.cov + Eigen::Matrix2d::Identity() *
    std::pow(p.tilt_process_std_deg * M_PI / 180, 2);
  const Eigen::Matrix2d info = frozen ? Eigen::Matrix2d::Zero().eval() : predicted.inverse().eval();
  const Eigen::Vector2d support_mean(p.support_tilt_roll_deg * M_PI / 180,
    p.support_tilt_pitch_deg * M_PI / 180);
  const double support_info = p.support_tilt_enable ?
    1 / std::pow(p.support_tilt_std_deg * M_PI / 180, 2) : 0;
  Vec5 support_pose = Vec5::Zero(); support_pose.segment<2>(2) = support_mean;
  const Eigen::Vector3d support_normal = Pose(support_pose, 0).R.col(2);
  const auto supportAngle = [&](const Vec5 & x) {
      const Eigen::Vector3d up = Pose(x, 0).R.col(2);
      return std::atan2(up.cross(support_normal).norm(), up.dot(support_normal));
    };
  const auto withinSupport = [&](const Vec5 & x) {
      return !p.support_tilt_enable ||
             (x.allFinite() && supportAngle(x) <= p.support_tilt_limit_deg * M_PI / 180);
    };
  const auto priorCost = [&](const Vec5 & x) {
      const Eigen::Vector2d d = x.segment<2>(2) - prior_mean;
      const double temporal = frozen ? 0.0 : d.dot(info * d);
      return p.support_tilt_enable ? temporal +
        support_info * supportTiltResidual(Pose(x, 0), support_normal).residual.squaredNorm() : temporal;
    };
  StepBlockIcpParams fit_params = p;
  double face_scale = 1, bracket_scale = 1;
  std::array<Vec5, 4> starts;
  for (int k = 0; k < 4; ++k) {
    starts[k] << detection.base_center.x(), detection.base_center.y(),
      prior_mean[0], prior_mean[1], detection.yaw_h + k * M_PI_2;
  }
  const auto gate = [&](const Mat5 & face_h) {
      const Eigen::Vector2d eigenvalues = face_h.topLeftCorner<2, 2>().selfadjointView<Eigen::Lower>().eigenvalues();
      const double ratio = eigenvalues.maxCoeff() > 0 ?
        std::max(0.0, eigenvalues.minCoeff()) / eigenvalues.maxCoeff() : 0;
      const bool enabled = p.bracket_gate_mode == "off" || p.silhouette_always_on || ratio < p.silhouette_gate;
      fit_params.silhouette_enable = p.silhouette_enable && enabled;
      fit_params.extent_enable = p.extent_enable && enabled;
      return ratio;
    };
  const auto gate_weights = weights_at(starts[0]);
  gate(evaluate(rays, mesh, faces, edges, starts[0], z, p, 1, 1, nullptr, &triangles,
    nullptr, nullptr, weights_ptr(gate_weights)).face_H);
  std::array<Vec5, 4> solutions = starts;
  std::array<Evaluation, 4> evaluations;
  std::array<int, 4> iterations{};
  std::array<double, 4> costs{};
  costs.fill(std::numeric_limits<double>::infinity());
  int diagnostic_pass = 0;
  std::array<double, 4> rescue_offsets{};
  struct Solve
  {
    int k = 0, iterations = 0, rejected_trials = 0;
    double rescue_deg = 0, cost = 0;
    Vec5 x; Evaluation e;
    StepBlockHypothesisDiagnostic attempt;
  };
  // Writes nothing outside its own result, so solves may run side by side.
  const auto solve_hypothesis = [&](int k, double rescue_deg) {
    Solve out; out.k = k; out.rescue_deg = rescue_deg;
    Vec5 x = starts[k]; x[4] += rescue_deg * M_PI / 180;
    // Reset an infeasible seed to the fixed support normal, never clamp a fitted pose.
    if (p.support_tilt_enable && !frozen && !withinSupport(x)) {
      const Eigen::Vector3d local = Eigen::AngleAxisd(-x[4], Eigen::Vector3d::UnitZ()) * support_normal;
      x[2] = std::asin(std::clamp(-local.y(), -1.0, 1.0));
      x[3] = std::atan2(local.x(), local.z());
    }
    auto weights = weights_at(x);
    auto e = evaluate(rays, mesh, faces, edges, x, z, fit_params, face_scale, bracket_scale,
      &brackets, &triangles, nullptr, nullptr, weights_ptr(weights));
    auto & attempt = out.attempt;
    if (p.collect_diagnostics) {
      attempt.pass = diagnostic_pass; attempt.k = k; attempt.rescue_deg = rescue_deg;
      attempt.initial_prior = priorCost(x); attempt.initial_cost = e.cost + attempt.initial_prior;
    }
    double lambda = 1e-3;
    for (int it = 0; it < p.max_iter; ++it) {
      ++out.iterations;
      Mat5 h = e.H; Vec5 g = e.g;
      h.block<2, 2>(2, 2) += info; g.segment<2>(2) += info * (x.segment<2>(2) - prior_mean);
      if (p.support_tilt_enable) {
        const auto support = supportTiltResidual(Pose(x, 0), support_normal);
        h += support_info * support.jacobian.transpose() * support.jacobian;
        g += support_info * support.jacobian.transpose() * support.residual;
      }
      if (frozen) {
        h.middleRows<2>(2).setZero(); h.middleCols<2>(2).setZero();
        h.block<2, 2>(2, 2).setIdentity(); g.segment<2>(2).setZero();
      }
      const Vec5 diag = h.diagonal().cwiseMax(1.0);
      bool accepted = false; Vec5 delta = Vec5::Zero();
      for (int retry = 0; retry < 6; ++retry) {
        Mat5 damped = h; damped.diagonal() += lambda * diag;
        delta = -damped.ldlt().solve(g);
        if (!delta.allFinite()) {break;}
        const double scale = std::max({1.0, delta.head<2>().norm() / 0.01,
          delta.tail<3>().cwiseAbs().maxCoeff() / (3 * M_PI / 180)});
        delta /= scale;
        const Vec5 trial = x + delta;
        if (!withinSupport(trial)) {
          ++out.rejected_trials;
          lambda *= 10; continue;
        }
        auto next = evaluate(rays, mesh, faces, edges, trial, z, fit_params, face_scale, bracket_scale,
          &brackets, &triangles, nullptr, nullptr, weights_ptr(weights));
        if (next.cost + priorCost(trial) <= e.cost + priorCost(x)) {
          x = trial; e = std::move(next); lambda = std::max(1e-9, lambda / 3); accepted = true; break;
        }
        lambda *= 10;
      }
      if (accepted && p.edge_weight_L > 0) {
        // New outer correspondence/IRLS step: rebase cost, H and g together.
        weights = weights_at(x);
        e = evaluate(rays, mesh, faces, edges, x, z, fit_params, face_scale, bracket_scale,
          &brackets, &triangles, nullptr, nullptr, &weights);
      }
      if (!accepted || delta.norm() < 1e-5) {break;}
    }
    const double raw_cost = e.cost + priorCost(x);
    const double cost = std::isfinite(raw_cost) && withinSupport(x) ? raw_cost : std::numeric_limits<double>::infinity();
    if (p.collect_diagnostics) {
      attempt.eligible = withinSupport(x);
      attempt.final_cost = cost; attempt.final_prior = priorCost(x);
      attempt.roll_deg = x[2] * 180 / M_PI; attempt.pitch_deg = x[3] * 180 / M_PI;
    }
    out.x = x; out.e = std::move(e); out.cost = cost;
    return out;
  };
  const auto keep = [&](Solve s) {
    if (p.collect_diagnostics) {
      diagnostic.rejected_trials += s.rejected_trials; diagnostic.hypotheses.push_back(s.attempt);
    }
    // Retain the actual pose/evaluation for an infeasible frozen seed so the verdict can explain it.
    if (s.cost < costs[s.k] || (p.support_tilt_enable && s.rescue_deg == 0)) {
      rescue_offsets[s.k] = s.rescue_deg;
      solutions[s.k] = s.x; evaluations[s.k] = std::move(s.e); costs[s.k] = s.cost; iterations[s.k] = s.iterations;
    }
  };
  const auto solve_all = [&](const std::array<std::pair<int, double>, 4> & jobs) {
      if (p.threads <= 1) {
        for (const auto & [k, rescue_deg] : jobs) {keep(solve_hypothesis(k, rescue_deg));}
        return;
      }
      std::array<Solve, 4> solved;
      if (!parallelFor(4, p.threads, [&](int i) {solved[i] = solve_hypothesis(jobs[i].first, jobs[i].second);})) {
        result.threads_missing = true;
      }
      for (auto & one : solved) {keep(std::move(one));}
    };
  const auto solve_pass = [&](bool rescue) {
      costs.fill(std::numeric_limits<double>::infinity());
      solve_all({{{0, 0.0}, {1, 0.0}, {2, 0.0}, {3, 0.0}}});
      const int best = static_cast<int>(std::min_element(costs.begin(), costs.end()) - costs.begin());
      const int rescue_k = detector_quadrant ? 0 : best;
      if (rescue) {solve_all({{{rescue_k, -6.0}, {rescue_k, 6.0}, {rescue_k, -12.0}, {rescue_k, 12.0}}});}
    };
  solve_pass(true);
  const int reference = detector_quadrant ? 0 :
    static_cast<int>(std::min_element(costs.begin(), costs.end()) - costs.begin());
  if (p.collect_diagnostics) {
    diagnostic.pre_scale_k = reference; diagnostic.rescue_deg = rescue_offsets[reference];
  }
  const auto & proposal = evaluations[reference];
  result.face_xy_ratio = gate(proposal.face_H);
  result.silhouette_active = fit_params.silhouette_enable &&
    std::any_of(brackets.begin(), brackets.end(), [](const ExtentBracket & b) {return b.inner.edge;});
  const auto reference_weights = weights_at(solutions[reference]);
  const auto reference_groups = evaluate(rays, mesh, faces, edges, solutions[reference], z, fit_params, 1, 1,
    &brackets, &triangles, nullptr, nullptr, weights_ptr(reference_weights));
  const int dimensions = frozen ? 3 : 5;
  face_scale = std::max(1.0, reference_groups.face_chi2 / std::max(1, reference_groups.hits - dimensions));
  bracket_scale = std::max(1.0, reference_groups.extent_chi2 / std::max(1, reference_groups.extents - dimensions));
  // Preserve CSV compatibility: edge/extent scales now alias the single bracket group.
  result.face_scale = face_scale; result.edge_scale = bracket_scale; result.extent_scale = bracket_scale;
  starts = solutions;
  const auto first_iterations = iterations;
  diagnostic_pass = 1;
  solve_pass(false);
  for (int k = 0; k < 4; ++k) {iterations[k] += first_iterations[k];}
  std::array<int, 4> order{0, 1, 2, 3};
  std::stable_sort(order.begin(), order.end(), [&](int a, int b) {return costs[a] < costs[b];});
  int k = detector_quadrant ? 0 : order[0];
  result.cost_best_k = order[0];
  result.quadrant_conflict = detector_quadrant && order[0] != 0;
  if (p.collect_diagnostics) {diagnostic.post_scale_k = k;}
  const int rival = detector_quadrant ? (order[0] == 0 ? order[1] : order[0]) : order[1];
  result.cost_margin = (costs[rival] - costs[k]) / std::max(costs[k], 1e-12);
  if (p.support_tilt_enable && !std::isfinite(costs[k])) {result.cost_margin = 0;}
  result.ambiguous = result.cost_margin < p.ambiguity_margin;
  if (result.ambiguous && prev_yaw && !detector_quadrant) {
    for (int candidate : order) {
      if ((costs[candidate] - costs[order[0]]) / std::max(costs[order[0]], 1e-12) >= p.ambiguity_margin) {continue;}
      if (std::abs(std::remainder(solutions[candidate][4] - *prev_yaw, 2 * M_PI)) <
        std::abs(std::remainder(solutions[k][4] - *prev_yaw, 2 * M_PI))) {k = candidate;}
    }
  }
  const auto & x = solutions[k]; const auto & e = evaluations[k];
  result.k = k; result.t = {x[0], x[1], z}; result.roll = x[2]; result.pitch = x[3];
  result.yaw = std::remainder(x[4], 2 * M_PI); result.cost = costs[k]; result.iterations = iterations[k];
  result.n_face = e.faces; result.n_hit = e.hits; result.n_miss = e.misses; result.n_edge = e.edges;
  result.hit_idx = e.hit_idx;
  result.rms_range_mm = e.hits ? 1000 * std::sqrt(e.range2 / e.hits) : 0;
  if (e.hits) {
    result.face_residual_std_mm = 1000 * std::sqrt(std::max(0.0,
      e.face_residual2 / e.hits - std::pow(e.face_residual_sum / e.hits, 2)));
    result.range_residual_std_mm = 1000 * std::sqrt(std::max(0.0,
      e.range2 / e.hits - std::pow(e.range_sum / e.hits, 2)));
  }
  // Count ring/physical-face extrema adjacent to a MISS in the fixed face-candidate set.
  struct RowFace {int row, face, lo, hi;};
  std::vector<RowFace> row_faces;
  if (!e.miss_idx.empty() && cloud.width > 0) {
    for (std::size_t i = 0; i < e.hit_idx.size(); ++i) {
      const int row = e.hit_idx[i] / cloud.width, col = e.hit_idx[i] % cloud.width, face = e.hit_faces[i];
      auto found = std::find_if(row_faces.begin(), row_faces.end(), [&](const RowFace & group) {
          return group.row == row && boxId(mesh, face) == boxId(mesh, group.face) &&
            mesh.n[face].dot(mesh.n[group.face]) > .999;
        });
      if (found == row_faces.end()) {row_faces.push_back({row, face, col, col});}
      else {found->lo = std::min(found->lo, col); found->hi = std::max(found->hi, col);}
    }
  }
  std::vector<int> adjacent_rows;
  for (const auto & group : row_faces) {
    const int left = group.row * cloud.width + (group.lo + cloud.width - 1) % cloud.width;
    const int right = group.row * cloud.width + (group.hi + 1) % cloud.width;
    if (std::find(e.miss_idx.begin(), e.miss_idx.end(), left) != e.miss_idx.end() ||
      std::find(e.miss_idx.begin(), e.miss_idx.end(), right) != e.miss_idx.end()) {
      if (std::find(adjacent_rows.begin(), adjacent_rows.end(), group.row) == adjacent_rows.end()) {
        adjacent_rows.push_back(group.row);
      }
    }
  }
  result.adjacent_miss_rows = static_cast<int>(adjacent_rows.size());
  // Diagnostic rank excludes the silhouette and prior; units are metres/radians.
  const Eigen::Vector3d pe_face = planarInformation(e.face_H).selfadjointView<Eigen::Lower>().eigenvalues();
  const double threshold = pe_face.maxCoeff() * 1e-3;
  for (int k = 0; k < 3; ++k) {if (pe_face[k] > threshold) {++result.rank;}}  // Eigen 3.3: no range-for
  if (result.rank == 3) {result.cond = pe_face.maxCoeff() / pe_face.minCoeff();}
  result.face_chi2_dof = e.face_chi2 / std::max(1, e.hits - dimensions);
  result.extent_chi2_dof = e.extent_chi2 / std::max(1, e.extents - dimensions); result.n_extent = e.extents;
  result.edge_chi2_dof = result.extent_chi2_dof;
  // Propagate only measurement + temporal information. The fixed support prior is not
  // another independent measurement at each frame, so never feed it back through tilt.cov.
  const Mat5 temporal_cov = posteriorCovariance(e.H, info, 1, frozen);
  Mat5 posterior_h = e.H;
  if (p.support_tilt_enable) {
    const auto support = supportTiltResidual(Pose(x, 0), support_normal);
    posterior_h += support_info * support.jacobian.transpose() * support.jacobian;
  }
  const Mat5 legacy_cov = p.support_tilt_enable ? posteriorCovariance(posterior_h, info, 1, frozen) : temporal_cov;
  result.cov = legacy_cov;
  result.cov_legacy_yaw_std_deg = std::sqrt(std::max(0.0, legacy_cov(4, 4))) * 180 / M_PI;
  if (p.cov_model != 0 && cloud.width > 0) {
    CovarianceScores scores;
    const auto covariance_weights = weights_at(x);
    evaluate(rays, mesh, faces, edges, x, z, fit_params, face_scale, bracket_scale,
      &brackets, &triangles, nullptr, nullptr, weights_ptr(covariance_weights), &scores, cloud.width);
    const Mat5 row_excess = clusterMeat(scores.rows, legacy_cov) - scores.independent;
    const Mat5 col_excess = clusterMeat(scores.cols, legacy_cov) - scores.independent;
    result.cov_rows = static_cast<int>(scores.rows.size());
    result.cov_cols = static_cast<int>(scores.cols.size());
    result.cov_row_yaw_std_deg = std::sqrt(clusterCovariance(legacy_cov, row_excess)(4, 4)) * 180 / M_PI;
    result.cov_col_yaw_std_deg = std::sqrt(clusterCovariance(legacy_cov, col_excess)(4, 4)) * 180 / M_PI;
    // Separate positive components: sampling noise in one block partition must
    // not cancel positive correlation in the other (only 6-7 rows are typical).
    result.cov = clusterCovariance(legacy_cov, row_excess) +
      clusterCovariance(legacy_cov, col_excess) - legacy_cov;
  }
  result.yaw_posterior_std_deg = std::sqrt(std::max(0.0, result.cov(4, 4))) * 180 / M_PI;
  const std::array<int, 4> correlated{2, 3, 0, 1};
  for (std::size_t j = 0; j < correlated.size(); ++j) {
    const int i = correlated[j];
    const double denominator = std::sqrt(std::max(0.0, result.cov(4, 4) * result.cov(i, i)));
    result.yaw_correlations[j] = denominator > 0 ? result.cov(4, i) / denominator : 0;
  }
  if (result.ambiguous) {result.cov(4, 4) = std::max(result.cov(4, 4), M_PI * M_PI / 16);}
  const Eigen::Vector2d pe = e.H.topLeftCorner<2, 2>().selfadjointView<Eigen::Lower>().eigenvalues();
  const bool observable = pe.maxCoeff() > 0 && pe.minCoeff() / pe.maxCoeff() >= 1e-3 &&
    e.H(4, 4) >= p.yaw_info_min;
  const bool diverged = !std::isfinite(costs[k]) || !x.allFinite() || (result.t.head<2>() - detection.base_center.head<2>()).norm() >= 0.10 ||
    std::abs(std::remainder(x[4] - detection.yaw_h - k * M_PI_2, 2 * M_PI)) >= M_PI / 6;
  result.verdict = !withinSupport(x) ? "support tilt limit" : diverged ? "diverged" : e.hits < p.min_hits ? "too few hits" :
    (e.faces < 2 && e.extents < 2) || !observable ? "unobservable" :
    result.ambiguous ? "ambiguous" : "ok";
  result.valid = result.verdict == "ok" || result.verdict == "ambiguous";
  // In support mode rejected/ambiguous poses must not alter either temporal state component.
  if (!p.support_tilt_enable || (!result.ambiguous && withinSupport(x))) {
    tilt.cov = predicted;
    if (result.valid) {tilt.mean = x.segment<2>(2); tilt.cov = temporal_cov.block<2, 2>(2, 2);}
    if (frozen) {tilt.mean.setZero(); tilt.cov.setZero();}
  }
  result.us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - start).count();
  // Exclude optional dump/profiling overhead from the optimizer runtime measurement.
  const auto final_weights = p.collect_diagnostics || p.collect_yaw_profile ?
    edgeWeights(cloud, rays, mesh, triangles, physical_ids.empty() ? physicalFaceIds(mesh, faces) : physical_ids,
      Pose(x, z), p) : std::vector<EdgeWeight>{};
  if (p.collect_diagnostics) {
    diagnostic.rays = static_cast<int>(rays.size());
    diagnostic.edge_only = result.n_flagged; diagnostic.range_miss = e.misses; diagnostic.hit = e.hits;
    diagnostic.max_abs_tilt_deg = x.segment<2>(2).cwiseAbs().maxCoeff() * 180 / M_PI;
    diagnostic.support_tilt_deg = supportAngle(x) * 180 / M_PI;
    diagnostic.margin = result.cost_margin; diagnostic.verdict = result.verdict;
    evaluate(rays, mesh, faces, edges, x, z, fit_params, face_scale, bracket_scale,
      &brackets, &triangles, &result.bracket_diagnostics, &cloud, weights_ptr(final_weights));
    for (std::size_t j = 0; j < rays.size(); ++j) {
      const auto & ray = rays[j]; const auto & w = final_weights[j];
      result.face_diagnostics.push_back({ray.index, ray.band, ray.edge,
        std::find(e.hit_idx.begin(), e.hit_idx.end(), ray.index) != e.hit_idx.end(),
        w.face_id, w.alpha_deg, w.d_sil, w.d_cor, w.d_row, w.s,
        ray.edge ? "edge-only" :
        std::find(e.hit_idx.begin(), e.hit_idx.end(), ray.index) != e.hit_idx.end() ? "hit" :
        std::find(e.miss_idx.begin(), e.miss_idx.end(), ray.index) != e.miss_idx.end() ? "range-miss" : "incidence"});
    }
    for (std::size_t j = 0; j < detection.roi_idx.size(); ++j) {
      const int index = detection.roi_idx[j];
      if (std::any_of(rays.begin(), rays.end(), [&](const Ray & ray) {return ray.index == index;})) {continue;}
      StepBlockFaceDiagnostic omitted;
      omitted.index = index; omitted.band = detection.roi_band[j]; omitted.excluded = true;
      omitted.reason = index < 0 || static_cast<std::size_t>(index) >= cloud.valid.size() ||
        !cloud.valid[index] ? "invalid-point" : "band";
      result.face_diagnostics.push_back(omitted);
    }
  }
  if (p.collect_yaw_profile) {
    // Conditional profile: hold x/y/roll/pitch and group scales at the converged values.
    std::vector<std::pair<int, int>> previous_associations;
    for (int j = -60; j <= 60; ++j) {
      Vec5 trial = x; trial[4] += j * .25 * M_PI / 180;
      const auto sample = evaluate(rays, mesh, faces, edges, trial, z, fit_params,
        face_scale, bracket_scale, &brackets, &triangles, nullptr, nullptr, weights_ptr(final_weights));
      const auto faces_only = evaluate(rays, mesh, faces, edges, trial, z, fit_params,
        face_scale, bracket_scale, nullptr, &triangles, nullptr, nullptr, weights_ptr(final_weights));
      double least_squares = faces_only.misses * huber(3 * p.huber_delta, p.huber_delta) / face_scale;
      double propagated_range = least_squares;
      const Pose trial_pose(trial, z);
      std::vector<std::pair<int, int>> associations;
      for (std::size_t h = 0; h < sample.hit_idx.size(); ++h) {
        const auto ray = std::find_if(rays.begin(), rays.end(), [&](const Ray & r) {return r.index == sample.hit_idx[h];});
        const int face = sample.hit_faces[h];
        const double u = faceResidual(*ray, trial_pose, mesh.a[face], mesh.n[face], fit_params, nullptr, p.edge_weight_L > 0 ? final_weights[ray - rays.begin()].s : 1);
        least_squares += u * u / face_scale;
        const Eigen::Vector3d normal = trial_pose.R * mesh.n[face];
        const double incidence = normal.dot(ray->d);
        const double plane_error = normal.dot(ray->p - trial_pose.t) - mesh.n[face].dot(mesh.a[face]);
        const double range_error = plane_error / incidence;
        const double range_variance = variance(*ray, normal, fit_params) / (incidence * incidence);
        propagated_range += range_error * range_error / range_variance / face_scale;
        // Identify the physical face, ignoring its triangulation diagonal.
        int physical = face;
        for (int other : faces) {
          if (boxId(mesh, other) == boxId(mesh, face) && mesh.n[other].dot(mesh.n[face]) > .999) {
            physical = std::min(physical, other);
          }
        }
        associations.emplace_back(ray->index, physical);
      }
      int changes = 0;
      if (j != -60) {
        for (const auto & pair : associations) {
          changes += std::find(previous_associations.begin(), previous_associations.end(), pair) == previous_associations.end();
        }
        for (const auto & pair : previous_associations) {
          changes += std::find(associations.begin(), associations.end(), pair) == associations.end();
        }
      }
      std::vector<std::array<int, 3>> transitions;
      if (j != -60) {
        for (const auto & pair : associations) {
          const auto previous = std::find_if(previous_associations.begin(), previous_associations.end(),
            [&](const auto & old) {return old.first == pair.first;});
          if (previous == previous_associations.end() || previous->second != pair.second) {
            transitions.push_back({pair.first, previous == previous_associations.end() ? -1 : previous->second, pair.second});
          }
        }
      }
      previous_associations = std::move(associations);
      result.yaw_profile.push_back({j * .25, sample.cost + priorCost(trial), sample.hits,
        sample.misses, changes, least_squares + sample.cost - faces_only.cost + priorCost(trial),
        faces_only.cost + priorCost(trial),
        (sample.range2 / (p.sigma_r * p.sigma_r) + sample.misses * huber(3 * p.huber_delta, p.huber_delta)) / face_scale + sample.cost - faces_only.cost + priorCost(trial),
        propagated_range + sample.cost - faces_only.cost + priorCost(trial), std::move(transitions)});
    }
  }
  return result;
}
}  // namespace ouster_cluster
#endif  // OUSTER_CLUSTER__STEP_BLOCK_ICP_HPP_
