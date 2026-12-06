#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <limits>
#include <string>
#include <vector>
#include <Eigen/Core>
#include <Eigen/Cholesky>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace ouster_cluster
{
struct PhotoParams
{
  bool enable = true;
  int min_face_cols = 10, trim_cols = 2;
  double power = .5897309991087957, sigma_col = .5, noise = 20.2398852090747;
  double contrast_sigma = 5, band_lo_mm = 35, band_hi_mm = 75, yaw_sigma_deg = .5;

  bool valid() const
  {
    return min_face_cols >= 2 && trim_cols >= 0 &&
      std::isfinite(power) && power > 0 && std::isfinite(sigma_col) && sigma_col > 0 &&
      std::isfinite(noise) && noise >= 0 && std::isfinite(contrast_sigma) && contrast_sigma > 0 &&
      std::isfinite(band_lo_mm) && std::isfinite(band_hi_mm) &&
      band_lo_mm >= 20 && band_hi_mm <= 90 && band_lo_mm < band_hi_mm &&
      std::isfinite(yaw_sigma_deg) && yaw_sigma_deg > 0;
  }
};

struct PhotoResult
{
  bool valid = false;
  double yaw_rad = std::numeric_limits<double>::quiet_NaN();
  std::string reason = "no_valid_rows";
  int n_rows = 0;
  double w1 = 0, w2 = 0, level1 = 0, level2 = 0;
  double ratio = std::numeric_limits<double>::quiet_NaN();
};

namespace step_photo
{
inline double median(std::vector<double> v)
{
  const auto n = v.size();
  if (!n) {return std::numeric_limits<double>::quiet_NaN();}
  std::nth_element(v.begin(), v.begin() + n / 2, v.end());
  const double hi = v[n / 2];
  return n % 2 ? hi : .5 * (hi + *std::max_element(v.begin(), v.begin() + n / 2));
}
inline double wrap(double x) {return std::remainder(x, 2 * M_PI);}
struct Face {int axis, sign; double az, mu;};
inline std::vector<Face> segments(double x, double y, double yaw)
{
  const double co = std::cos(yaw), si = std::sin(yaw), h = .0575;
  const std::array<double, 2> o{-x * co - y * si, x * si - y * co};
  const double a0 = std::atan2(y, x);
  std::vector<Face> out;
  for (int axis = 0; axis < 2; ++axis) {for (int sign : {-1, 1}) {
    const double bound = sign * h;
    if (sign * (o[axis] - bound) <= 0) {continue;}
    double az = 0;
    for (double end : {-h, h}) {
      const double u = axis == 0 ? bound : end, v = axis == 1 ? bound : end;
      az += a0 + wrap(std::atan2(y + u * si + v * co, x + u * co - v * si) - a0);
    }
    const double mx = x + (axis == 0 ? bound * co : -bound * si);
    const double my = y + (axis == 0 ? bound * si : bound * co);
    const double mu = std::abs(axis == 0 ? mx * co + my * si : -mx * si + my * co) / std::hypot(mx, my);
    out.push_back({axis, sign, az / 2, mu});
  }}
  return out;
}

using Vec = Eigen::Matrix<double, 5, 1>;
using Mat = Eigen::Matrix<double, 5, 5>;
struct Fit {Vec x; double sse;};

// Bounded damped least squares for the same blurred one/linear/two-level models
// as operational.py. Analytic derivatives keep the small row fits inexpensive.
inline Fit fit(const std::vector<double> & cols, const std::vector<double> & signal,
  double bg_l, double bg_r, double sigma, int model, Vec x, const Vec & lo,
  const Vec & hi, int iterations)
{
  const int k = model == 0 ? 3 : (model == 1 ? 4 : 5);
  const Vec scale = (Vec() << 1, 1, model == 2 ? 1 : 1000, 1000, 1000).finished();
  const auto evaluate = [&](const Vec & q, Mat * normal, Vec * gradient) {
      if (normal) {normal->setZero(); gradient->setZero();}
      double sse = 0;
      for (std::size_t i = 0; i < cols.size(); ++i) {
        if (!(signal[i] > 0) || !std::isfinite(signal[i])) {continue;}
        const double c = cols[i];
        const auto cdf = [&](double t) {
            const double z = t / sigma;
            if (z > 8) {return 1.0;} if (z < -8) {return 0.0;}
            return .5 * std::erfc(-z / std::sqrt(2.0));
          };
        const auto pdf = [&](double t) {
            const double z = t / sigma;
            return !normal || std::abs(z) > 8 ? 0.0 : std::exp(-.5 * z * z) / (sigma * std::sqrt(2 * M_PI));
          };
        const double l = cdf(c - q[0]), dl = pdf(c - q[0]);
        Vec j = Vec::Zero(); double predicted;
        if (model == 2) {
          const double m = cdf(c - q[1]), r = cdf(c - q[2]);
          predicted = bg_l + (q[3] - bg_l) * l + (q[4] - q[3]) * m + (bg_r - q[4]) * r;
          j << -(q[3] - bg_l) * dl, -(q[4] - q[3]) * pdf(c - q[1]),
            -(bg_r - q[4]) * pdf(c - q[2]), l - m, m - r;
        } else {
          const double r = cdf(c - q[1]), dr = pdf(c - q[1]), w = l - r;
          const double slope = model == 1 ? q[3] : 0, d = c - .5 * (q[0] + q[1]);
          predicted = bg_l * (1 - l) + bg_r * r + (q[2] + slope * d) * w;
          j[0] = (bg_l - q[2] - slope * d) * dl - .5 * slope * w;
          j[1] = (q[2] + slope * d - bg_r) * dr - .5 * slope * w;
          j[2] = w; if (model == 1) {j[3] = d * w;}
        }
        const double residual = predicted - signal[i]; sse += residual * residual;
        if (normal) {
          j = j.cwiseProduct(scale);
          normal->noalias() += j * j.transpose(); gradient->noalias() += j * residual;
        }
      }
      return sse;
    };
  double sse = evaluate(x, nullptr, nullptr), damping = .001;
  for (int it = 0; it < iterations; ++it) {
    Mat normal; Vec gradient; evaluate(x, &normal, &gradient);
    for (int i = 0; i < 5; ++i) {normal(i, i) += damping * std::max(normal(i, i), 1.0);}
    Vec delta = -normal.ldlt().solve(gradient).cwiseProduct(scale);
    for (int i = k; i < 5; ++i) {delta[i] = 0;}
    Vec next = (x + delta).cwiseMax(lo).cwiseMin(hi);
    const double trial = evaluate(next, nullptr, nullptr);
    if (trial < sse) {
      const double improvement = sse - trial; x = next; sse = trial; damping = std::max(1e-9, damping * .3);
      if (improvement < 1e-8 * std::max(1.0, sse)) {break;}
    } else {damping *= 10; if (damping > 1e12) {break;}}
  }
  return {x, sse};
}

struct RowResult
{
  bool valid = false;
  std::string reason = "short_signal";
  std::array<double, 2> level{}, width{};
};
inline RowResult segment(const std::vector<double> & c, const std::vector<double> & sig,
  double left, double right, const PhotoParams & p)
{
  RowResult out;
  if (c.size() < 12) {out.reason = "short_window"; return out;}
  const double bg_l = median({sig[0], sig[1], sig[2]});
  const double bg_r = median({sig[sig.size() - 3], sig[sig.size() - 2], sig.back()});
  if (!std::isfinite(bg_l) || !std::isfinite(bg_r)) {return out;}
  std::vector<double> interior;
  int n = 0;
  for (std::size_t i = 0; i < c.size(); ++i) {
    if (sig[i] > 0 && std::isfinite(sig[i])) {
      ++n; if (c[i] > left + 2 && c[i] < right - 2) {interior.push_back(sig[i]);}
    }
  }
  if (interior.size() < 8) {return out;}
  Vec x = Vec::Zero(), lo = Vec::Zero(), hi = Vec::Zero();
  double best = std::numeric_limits<double>::infinity(), mid = 0, a = 0, b = 0;
  for (double m = left + 5; m < right - 4; m += 1) {
    std::vector<double> v0, v1;
    for (std::size_t i = 0; i < c.size(); ++i) {
      if (c[i] > left + 2 && c[i] < right - 2 && sig[i] > 0 && std::isfinite(sig[i])) {
        (c[i] < m ? v0 : v1).push_back(sig[i]);
      }
    }
    if (v0.size() < 2 || v1.size() < 2) {continue;}
    const double a0 = median(v0), b0 = median(v1); double error = 0;
    for (double v : v0) {error += (v - a0) * (v - a0);}
    for (double v : v1) {error += (v - b0) * (v - b0);}
    if (error < best) {best = error; mid = m; a = a0; b = b0;}
  }
  if (!std::isfinite(best)) {out.reason = "short_faces"; return out;}
  x << left, mid, right, a, b;
  lo << left - 2, left + 4, right - 2, 0, 0;
  hi << left + 2, right - 4, right + 2, 65535, 65535;
  const auto two = fit(c, sig, bg_l, bg_r, p.sigma_col, 2, x, lo, hi, 100);
  const auto bic = [&](const Fit & f, int k) {return n * std::log(std::max(f.sse / n, 1.0)) + k * std::log(n);};
  if (std::abs(two.x[3] - two.x[4]) < p.contrast_sigma * p.noise)
  {out.reason = "no_step"; return out;}
  std::array<std::vector<std::size_t>, 2> ids;
  for (std::size_t i = 0; i < c.size(); ++i) {
    if (c[i] > two.x[0] && c[i] < two.x[1]) {ids[0].push_back(i);}
    if (c[i] >= two.x[1] && c[i] < two.x[2]) {ids[1].push_back(i);}
  }
  out.width = {static_cast<double>(ids[0].size()), static_cast<double>(ids[1].size())};
  if (ids[0].size() < static_cast<std::size_t>(p.min_face_cols) ||
    ids[1].size() < static_cast<std::size_t>(p.min_face_cols))
  {out.reason = "short_faces"; return out;}
  // Reject unusable widths before fitting competing models. This changes only
  // which rejection reason wins when both width and BIC would reject a row.
  x << left, right, median(interior), 0, 0;
  lo << left - 2, right - 2, 0, -1000, 0;
  hi << left + 2, right + 2, 65535, 1000, 0;
  const auto one = fit(c, sig, bg_l, bg_r, p.sigma_col, 0, x, lo, hi, 60);
  if (bic(two, 5) >= bic(one, 3)) {out.reason = "no_step"; return out;}
  const auto linear = fit(c, sig, bg_l, bg_r, p.sigma_col, 1, one.x, lo, hi, 60);
  if (bic(two, 5) >= bic(linear, 4)) {out.reason = "no_step"; return out;}
  for (int face = 0; face < 2; ++face) {
    std::vector<double> values;
    for (int j = p.trim_cols; j < static_cast<int>(ids[face].size()) - p.trim_cols; ++j) {
      const double v = sig[ids[face][j]]; if (v > 0 && std::isfinite(v)) {values.push_back(v);}
    }
    if (values.size() < 2) {out.reason = "missing"; return out;}
    out.level[face] = median(values);
  }
  out.valid = true; out.reason = "two_faces"; return out;
}
}  // namespace step_photo

inline PhotoResult estimatePhotoYaw(const sensor_msgs::msg::PointCloud2 & cloud,
  double icp_x, double icp_y, double zbase, double seed_yaw, const PhotoParams & params = {})
{
  using namespace step_photo;
  PhotoResult out;
  if (!params.enable) {out.reason = "disabled"; return out;}
  if (!params.valid() || !std::isfinite(icp_x) || !std::isfinite(icp_y) ||
    !std::isfinite(zbase) || !std::isfinite(seed_yaw)) {out.reason = "invalid_input"; return out;}
  auto faces = segments(icp_x, icp_y, seed_yaw);
  if (faces.size() != 2) {out.reason = "seed_one_face"; return out;}
  std::array<int, 4> offsets{-1, -1, -1, -1};
  const std::array<std::string, 4> names{"x", "y", "z", "intensity"};
  for (const auto & f : cloud.fields) {for (int k = 0; k < 4; ++k) {
    if (f.name == names[k] && f.datatype == sensor_msgs::msg::PointField::FLOAT32 &&
      f.count == 1 && static_cast<std::size_t>(f.offset) + 4 <= cloud.point_step)
    {offsets[k] = static_cast<int>(f.offset);}
  }}
  if (*std::min_element(offsets.begin(), offsets.end()) < 0 || cloud.height < 2 ||
    cloud.width == 0 || static_cast<std::size_t>(cloud.width) * cloud.point_step > cloud.row_step ||
    static_cast<std::size_t>(cloud.height) * cloud.row_step > cloud.data.size())
  {out.reason = "invalid_cloud"; return out;}
  const uint16_t endian = 1;
  const bool swap = cloud.is_bigendian != (*reinterpret_cast<const uint8_t *>(&endian) == 0);
  const auto field = [&](const uint8_t * pixel, int k) {
      std::array<uint8_t, 4> bytes; std::memcpy(bytes.data(), pixel + offsets[k], 4);
      if (swap) {std::reverse(bytes.begin(), bytes.end());}
      float value; std::memcpy(&value, bytes.data(), 4); return static_cast<double>(value);
    };
  std::array<std::vector<double>, 2> levels, widths, rejected_widths;
  std::vector<std::string> failures;
  const double a0 = std::atan2(icp_y, icp_x);
  for (uint32_t row = 0; row < cloud.height; ++row) {
    const auto * base = cloud.data.data() + static_cast<std::size_t>(row) * cloud.row_step;
    std::vector<int> roi, inner;
    std::vector<double> heights;
    double sc = 0, sa = 0, scc = 0, sca = 0;
    for (uint32_t col = 0; col < cloud.width; ++col) {
      const auto * pixel = base + static_cast<std::size_t>(col) * cloud.point_step;
      const double x = field(pixel, 0);
      if (!(std::abs(x - icp_x) < .13)) {continue;}
      const double y = field(pixel, 1);
      if (!(std::abs(y - icp_y) < .13)) {continue;}
      const double z = field(pixel, 2);
      if (!std::isfinite(z)) {continue;}
      if (z > zbase + .015 && z < zbase + .17) {
        roi.push_back(static_cast<int>(col)); heights.push_back(z - zbase);
        const double az = a0 + wrap(std::atan2(y, x) - a0);
        sc += col; sa += az; scc += static_cast<double>(col) * col; sca += col * az;
      }
      if (std::abs(x - icp_x) < .1 && std::abs(y - icp_y) < .1 && z > zbase + .02 && z < zbase + .09) {
        inner.push_back(static_cast<int>(col));
      }
    }
    if (roi.size() <= 6) {continue;}
    const double z = median(heights);
    if (!(z > params.band_lo_mm * .001 && z < params.band_hi_mm * .001)) {continue;}
    if (inner.size() < 12) {failures.push_back("short_roi"); continue;}
    if (inner.back() - inner.front() > static_cast<int>(cloud.width / 4)) {
      failures.push_back("short_roi"); continue;
    }
    const double left = inner.front() - .5, right = inner.back() + .5;
    const int start = std::max({0, roi.front() - 5, static_cast<int>(std::ceil(left - 3))});
    const int end = std::min({static_cast<int>(cloud.width) - 1, roi.back() + 5, static_cast<int>(std::floor(right + 3))});
    std::vector<double> cols, sig;
    for (int c = start; c <= end; ++c) {cols.push_back(c); sig.push_back(field(base + c * cloud.point_step, 3));}
    const auto result = segment(cols, sig, left, right, params);
    if (!result.valid) {
      failures.push_back(result.reason);
      if (result.width[0] > 0 && result.width[1] > 0) {
        rejected_widths[0].push_back(result.width[0]); rejected_widths[1].push_back(result.width[1]);
      }
      continue;
    }
    const double denom = roi.size() * scc - sc * sc;
    if (!(denom > 0)) {continue;}
    const bool increasing = (roi.size() * sca - sc * sa) / denom > 0;
    auto ordered = faces;
    std::sort(ordered.begin(), ordered.end(), [&](const Face & a, const Face & b) {return increasing ? a.az < b.az : a.az > b.az;});
    for (int i = 0; i < 2; ++i) {
      levels[ordered[i].axis].push_back(result.level[i]); widths[i].push_back(result.width[i]);
    }
  }
  if (levels[0].empty()) {
    if (!rejected_widths[0].empty()) {
      out.w1 = median(rejected_widths[0]); out.w2 = median(rejected_widths[1]);
    }
    if (!failures.empty()) {
      // Report the most common row rejection, with deterministic tie ordering.
      std::sort(failures.begin(), failures.end()); int best_count = 0;
      for (const auto & reason : failures) {
        const int count = static_cast<int>(std::count(failures.begin(), failures.end(), reason));
        if (count > best_count) {best_count = count; out.reason = reason;}
      }
    }
    return out;
  }
  out.n_rows = static_cast<int>(levels[0].size());
  out.level1 = median(levels[0]); out.level2 = median(levels[1]);
  out.ratio = out.level1 / out.level2; out.w1 = median(widths[0]); out.w2 = median(widths[1]);
  const auto cost = [&](double yaw) {
      const auto visible = segments(icp_x, icp_y, yaw);
      std::array<double, 2> mu{};
      for (const auto & f : visible) {for (const auto & want : faces) {
        if (f.axis == want.axis && f.sign == want.sign) {mu[f.axis] = f.mu;}
      }}
      if (!(mu[0] > 0 && mu[1] > 0)) {return 1e6;}
      const double residual = params.power * std::log(mu[0] / mu[1]) - std::log(out.ratio);
      return residual * residual;
    };
  double best = seed_yaw, best_cost = 1e6;
  for (int i = -80; i <= 80; ++i) {
    const double yaw = seed_yaw + i * .5 * M_PI / 180, error = cost(yaw);
    if (error < best_cost) {best = yaw; best_cost = error;}
  }
  double lo = best - .6 * M_PI / 180, hi = best + .6 * M_PI / 180;
  constexpr double golden = .6180339887498948482;
  double c = hi - golden * (hi - lo), d = lo + golden * (hi - lo), fc = cost(c), fd = cost(d);
  for (int i = 0; i < 48; ++i) {
    if (fc < fd) {hi = d; d = c; fd = fc; c = hi - golden * (hi - lo); fc = cost(c);}
    else {lo = c; c = d; fc = fd; d = lo + golden * (hi - lo); fd = cost(d);}
  }
  out.yaw_rad = wrap(.5 * (lo + hi));
  if (out.yaw_rad <= -M_PI) {out.yaw_rad += 2 * M_PI;}
  if (cost(out.yaw_rad) >= 1e6) {out.reason = "no_yaw_solution"; return out;}
  out.valid = true; out.reason = "valid"; return out;
}
}  // namespace ouster_cluster
