// box_detect_node: detect the 16x8x9 cm box standing on a reflective-tape
// cylinder and publish its 16x8-face normal AXIS. Pipeline: convert
// (reflectivity in the intensity slot) -> range/z crop -> tape anchor
// candidates (threshold + per-cluster reference points) -> anchor-relative
// box crop (above + behind the tape) -> verticality gate -> cluster ->
// rectangle fit (two faces) or the proven segment extractor (single face)
// -> ABSOLUTE length gates (16±tol OR 9±tol, hard caps) -> BevTracker ->
// /box_detect/normal arrows. Raw detections are split by source (ns
// "rect"/"seg") and gate (green = 16 side vouched, blue = 9 only, text
// label); confirmed tracks are the thick red arrows.
// Design: .sp/specs/2026-07-22-box-normal-detect-design.md
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <pcl_conversions/pcl_conversions.h>

#include "ouster_cluster/anchor_detect.hpp"
#include "ouster_cluster/bev_density.hpp"
#include "ouster_cluster/bev_lines.hpp"
#include "ouster_cluster/bev_tracker.hpp"
#include "ouster_cluster/box_fit.hpp"
#include "ouster_cluster/elevation_filter.hpp"
#include "ouster_cluster/ouster_convert.hpp"
#include "ouster_cluster/plane_detect.hpp"

namespace ouster_cluster
{

class BoxDetectNode : public rclcpp::Node
{
public:
  BoxDetectNode()
  : Node("box_detect_node")
  {
    input_topic_ = declare_parameter("input_topic", std::string("/ouster/points"));
    // reflectivity (distance-corrected, 0-255): a fixed anchor threshold
    // holds from 1 m to 3 m, unlike raw signal ("intensity").
    scalar_field_ = declare_parameter("scalar_field", std::string("reflectivity"));
    elev_prm_.enable = declare_parameter("elev_filter_enable", elev_prm_.enable);
    elev_prm_.min_deg = declare_parameter("elev_min_deg", elev_prm_.min_deg);
    elev_prm_.max_deg = declare_parameter("elev_max_deg", elev_prm_.max_deg);
    pre_.max_range = declare_parameter("preprocess_max_range", pre_.max_range);
    pre_.z_min = declare_parameter("preprocess_z_min", pre_.z_min);
    pre_.z_max = declare_parameter("preprocess_z_max", pre_.z_max);
    pre_.voxel_leaf = declare_parameter("preprocess_voxel_leaf", 0.0);
    anchor_refl_min_ = declare_parameter("anchor_refl_min", anchor_refl_min_);
    // per-frame, per-cluster gate verdict log — evidence gathering for
    // detection dropouts (which gate kills the candidate, with the numbers)
    debug_gate_log_ = declare_parameter("debug_gate_log", debug_gate_log_);
    // sparse-hit denoise: stray glints pass the threshold as a few scattered
    // points; the tape is a dense band -> cluster size gate removes the strays
    anchor_denoise_tol_ = declare_parameter("anchor_denoise_tol", anchor_denoise_tol_);
    anchor_denoise_min_points_ = static_cast<int>(
      declare_parameter("anchor_denoise_min_points", anchor_denoise_min_points_));
    // anchor reference point + anchor-relative box crop (stage 2)
    anchor_min_points_ = static_cast<int>(
      declare_parameter("anchor_min_points", anchor_min_points_));
    anchor_z_percentile_ =
      declare_parameter("anchor_z_percentile", anchor_z_percentile_);
    crop_prm_.xy_half = declare_parameter("box_xy_half", crop_prm_.xy_half);
    crop_prm_.z_lo = declare_parameter("box_z_lo", crop_prm_.z_lo);
    crop_prm_.z_hi = declare_parameter("box_z_hi", crop_prm_.z_hi);
    crop_prm_.behind_margin =
      declare_parameter("box_behind_margin", crop_prm_.behind_margin);
    // planar-point removal inside the crop (plate pipeline's verticality
    // gate, reused): an XY cell must span >= min_z_bins occupied z-bins to
    // survive — a flat surface (cylinder top, shelf) fills only ONE bin.
    // min_z_bins 0 disables the whole stage.
    box_bev_.min_density = 0.0;  // density band-pass off: the crop is already
                                 // tight, only the z-bin verticality matters
    box_bev_.cell_size = declare_parameter("box_bev_cell_size", box_bev_.cell_size);
    box_bev_.z_bin = declare_parameter("box_bev_z_bin", box_bev_.z_bin);
    box_bev_.min_pts_per_bin = static_cast<int>(
      declare_parameter("box_bev_min_pts_per_bin", box_bev_.min_pts_per_bin));
    box_bev_.min_z_bins = static_cast<int>(
      declare_parameter("box_bev_min_z_bins", 2));
    box_bev_.dual_grid = declare_parameter("box_bev_dual_grid", true);
    box_bev_.drop_lonely = declare_parameter("box_bev_drop_lonely", true);
    // stage 3: cluster -> rectangle fit / segment fallback -> length gates
    box_cluster_tol_ = declare_parameter("box_cluster_tol", box_cluster_tol_);
    box_cluster_min_points_ = static_cast<int>(
      declare_parameter("box_cluster_min_points", box_cluster_min_points_));
    box_recover_xy_half_ =
      declare_parameter("box_recover_xy_half", box_recover_xy_half_);
    fit_prm_.len_a = declare_parameter("box_len_a", fit_prm_.len_a);
    fit_prm_.tol_a = declare_parameter("box_tol_a", fit_prm_.tol_a);
    fit_prm_.len_b = declare_parameter("box_len_b", fit_prm_.len_b);
    fit_prm_.tol_b = declare_parameter("box_tol_b", fit_prm_.tol_b);
    fit_prm_.height = declare_parameter("box_height", fit_prm_.height);
    fit_prm_.tol_h = declare_parameter("box_tol_h", fit_prm_.tol_h);
    fit_prm_.degenerate_b =
      declare_parameter("box_degenerate_b", fit_prm_.degenerate_b);
    box_seg_max_width_ =
      declare_parameter("box_seg_max_width", box_seg_max_width_);
    // normal-axis tracker (pi-fold yaw EMA + constant-velocity prediction)
    trk_prm_.match_distance = declare_parameter("track_match_distance", trk_prm_.match_distance);
    trk_prm_.pos_alpha = declare_parameter("track_pos_alpha", trk_prm_.pos_alpha);
    trk_prm_.vel_alpha = declare_parameter("track_vel_alpha", trk_prm_.vel_alpha);
    trk_prm_.yaw_alpha = declare_parameter("track_yaw_alpha", trk_prm_.yaw_alpha);
    trk_prm_.confirm_frames = declare_parameter("track_confirm_frames", trk_prm_.confirm_frames);
    trk_prm_.max_missed = declare_parameter("track_max_missed", trk_prm_.max_missed);
    trk_prm_.max_dt = declare_parameter("track_max_dt", trk_prm_.max_dt);

    param_cb_ = add_on_set_parameters_callback(
      std::bind(&BoxDetectNode::onSetParams, this, std::placeholders::_1));

    auto qos = rclcpp::SensorDataQoS();
    sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      input_topic_, qos,
      std::bind(&BoxDetectNode::onCloud, this, std::placeholders::_1));
    // tape points passing the reflectivity threshold — bring-up/tuning view
    pub_anchor_points_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/box_detect/anchor_points", qos);
    // box-candidate points cropped relative to the anchor (stage-2 check:
    // this cloud should contain the box and nothing else)
    pub_box_crop_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/box_detect/box_crop", qos);
    // one sphere per candidate anchor (every qualifying tape-band cluster)
    pub_anchor_markers_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/box_detect/anchor_markers", 10);
    // normal-axis arrows: raw detections split by source (ns "rect"/"seg")
    // and gate (green = 16 matched, blue = 9 only, text label "R 16+9" etc.);
    // confirmed tracks as thick red "tracked" arrows
    pub_normal_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/box_detect/normal", 10);

    RCLCPP_INFO(
      get_logger(), "box_detect_node up (stage 1: anchor). input=%s scalar=%s",
      input_topic_.c_str(), scalar_field_.c_str());
  }

private:
  rcl_interfaces::msg::SetParametersResult onSetParams(
    const std::vector<rclcpp::Parameter> & params)
  {
    for (const auto & p : params) {
      const auto & n = p.get_name();
      if (n == "scalar_field") {scalar_field_ = p.as_string();}
      else if (n == "elev_filter_enable") {elev_prm_.enable = p.as_bool();}
      else if (n == "elev_min_deg") {elev_prm_.min_deg = p.as_double();}
      else if (n == "elev_max_deg") {elev_prm_.max_deg = p.as_double();}
      else if (n == "preprocess_max_range") {pre_.max_range = p.as_double();}
      else if (n == "preprocess_z_min") {pre_.z_min = p.as_double();}
      else if (n == "preprocess_z_max") {pre_.z_max = p.as_double();}
      else if (n == "preprocess_voxel_leaf") {pre_.voxel_leaf = p.as_double();}
      else if (n == "anchor_refl_min") {anchor_refl_min_ = p.as_double();}
      else if (n == "debug_gate_log") {debug_gate_log_ = p.as_bool();}
      else if (n == "anchor_denoise_tol") {anchor_denoise_tol_ = p.as_double();}
      else if (n == "anchor_denoise_min_points") {
        anchor_denoise_min_points_ = static_cast<int>(p.as_int());
      }
      else if (n == "anchor_min_points") {anchor_min_points_ = static_cast<int>(p.as_int());}
      else if (n == "anchor_z_percentile") {anchor_z_percentile_ = p.as_double();}
      else if (n == "box_xy_half") {crop_prm_.xy_half = p.as_double();}
      else if (n == "box_z_lo") {crop_prm_.z_lo = p.as_double();}
      else if (n == "box_z_hi") {crop_prm_.z_hi = p.as_double();}
      else if (n == "box_behind_margin") {crop_prm_.behind_margin = p.as_double();}
      else if (n == "box_bev_cell_size") {box_bev_.cell_size = p.as_double();}
      else if (n == "box_bev_z_bin") {box_bev_.z_bin = p.as_double();}
      else if (n == "box_bev_min_pts_per_bin") {
        box_bev_.min_pts_per_bin = static_cast<int>(p.as_int());
      }
      else if (n == "box_bev_min_z_bins") {box_bev_.min_z_bins = static_cast<int>(p.as_int());}
      else if (n == "box_bev_dual_grid") {box_bev_.dual_grid = p.as_bool();}
      else if (n == "box_bev_drop_lonely") {box_bev_.drop_lonely = p.as_bool();}
      else if (n == "box_cluster_tol") {box_cluster_tol_ = p.as_double();}
      else if (n == "box_cluster_min_points") {
        box_cluster_min_points_ = static_cast<int>(p.as_int());
      }
      else if (n == "box_recover_xy_half") {box_recover_xy_half_ = p.as_double();}
      else if (n == "box_len_a") {fit_prm_.len_a = p.as_double();}
      else if (n == "box_tol_a") {fit_prm_.tol_a = p.as_double();}
      else if (n == "box_len_b") {fit_prm_.len_b = p.as_double();}
      else if (n == "box_tol_b") {fit_prm_.tol_b = p.as_double();}
      else if (n == "box_height") {fit_prm_.height = p.as_double();}
      else if (n == "box_tol_h") {fit_prm_.tol_h = p.as_double();}
      else if (n == "box_degenerate_b") {fit_prm_.degenerate_b = p.as_double();}
      else if (n == "box_seg_max_width") {box_seg_max_width_ = p.as_double();}
      else if (n == "track_match_distance") {trk_prm_.match_distance = p.as_double();}
      else if (n == "track_pos_alpha") {trk_prm_.pos_alpha = p.as_double();}
      else if (n == "track_vel_alpha") {trk_prm_.vel_alpha = p.as_double();}
      else if (n == "track_yaw_alpha") {trk_prm_.yaw_alpha = p.as_double();}
      else if (n == "track_confirm_frames") {trk_prm_.confirm_frames = static_cast<int>(p.as_int());}
      else if (n == "track_max_missed") {trk_prm_.max_missed = static_cast<int>(p.as_int());}
      else if (n == "track_max_dt") {trk_prm_.max_dt = p.as_double();}
    }
    rcl_interfaces::msg::SetParametersResult res;
    res.successful = true;
    return res;
  }

  void onCloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    // convert + NaN/elevation cut in one pass, reflectivity -> intensity slot
    auto cloud = fromOusterMsg(*msg, scalar_field_, elev_prm_);
    if (cloud->empty()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "empty cloud after conversion (missing x/y/z or %s field? "
        "driver needs point_type:=original for reflectivity)",
        scalar_field_.c_str());
      return;
    }
    // range/z crop: keeps distant reflectors (signs, vests) out of the anchor
    cloud = preprocessCloud(cloud, pre_);

    // threshold -> candidate tape bands (every qualifying cluster). Each band
    // gets its own anchor + crop; which candidate is the real target is
    // decided downstream by the box gates, not here.
    const auto raw_anchors = filterAnchorPoints(cloud, anchor_refl_min_);
    const auto bands = anchorClusters(
      raw_anchors, anchor_denoise_tol_, anchor_denoise_min_points_);

    // union of the candidate bands = exactly what the anchors are computed from
    auto band_union = Cloud::Ptr(new Cloud());
    for (const auto & b : bands) {
      for (const auto & p : b->points) {band_union->push_back(p);}
    }
    band_union->width = band_union->size();
    band_union->height = 1;
    sensor_msgs::msg::PointCloud2 ros_anchors;
    pcl::toROSMsg(*band_union, ros_anchors);
    ros_anchors.header = msg->header;
    pub_anchor_points_->publish(ros_anchors);

    // stage 2: per-band anchor -> per-anchor crop; publish the union for RViz
    crop_prm_.refl_exclude = anchor_refl_min_;  // tape points stay out
    std::vector<Anchor> anchors;
    std::vector<Cloud::Ptr> crops;
    auto crop_union = Cloud::Ptr(new Cloud());
    for (const auto & b : bands) {
      Anchor a;
      if (!computeAnchor(b, anchor_min_points_, anchor_z_percentile_, a)) {continue;}
      anchors.push_back(a);
      auto c = cropBoxCandidates(cloud, a, crop_prm_);
      // verticality gate (plate pipeline reuse): drops flat surfaces inside
      // the crop; the surviving points' intensity becomes the cell density
      if (box_bev_.min_z_bins > 0) {c = computeBevDensity(c, box_bev_);}
      crops.push_back(c);
      for (const auto & p : c->points) {crop_union->push_back(p);}
    }
    crop_union->width = crop_union->size();
    crop_union->height = 1;
    sensor_msgs::msg::PointCloud2 ros_crop;
    pcl::toROSMsg(*crop_union, ros_crop);
    ros_crop.header = msg->header;
    pub_box_crop_->publish(ros_crop);
    publishAnchorMarkers(anchors, msg->header);

    // stage 3 — PLATE-pipeline architecture: extract segments FIRST on the
    // gated crop (the extractor's cell-graph connectivity IS the detector;
    // no euclidean pre-clustering), then each segment seeds a plate-style
    // recover re-cluster that restores the full box points, and the final
    // judgment (rectangle fit + absolute gates) runs on the recovered
    // cluster. Mirrors the plate's density -> extract -> recover -> fit.
    std::vector<RawDetection> dets;
    std::string gate_dbg;  // per-seed verdicts when debug_gate_log
    char dbg[192];
    BevLineParams lp;
    lp.cell_size = box_bev_.cell_size;
    lp.min_cells = 3;
    lp.max_width = box_seg_max_width_;
    lp.min_length = 0.05;
    lp.max_length = fit_prm_.len_a + fit_prm_.tol_a;
    // anti-flicker connectivity — the PLATE launch values that fixed its
    // detection flicker (measured 2026-07-13/14), not the defaults
    lp.touch_connect = true;
    lp.touch_gap = 0.015;
    lp.touch_xy_gap = 0.03;
    lp.touch_min_matched = 4;
    lp.touch_min_ratio = 0.6;
    lp.z_med_gap = 0.04;
    lp.diag_flank_gate = true;
    lp.top_tol = 0.10;
    lp.top_step = 0.0;
    BevRefineParams rp;
    rp.band = 0.03;
    rp.min_points = 10;
    PlateRecoverParams rec_prm;
    rec_prm.xy_half = box_recover_xy_half_;
    rec_prm.z_margin_below = 0.0;  // cylinder-top guard: keep tight (plate's
                                   // floor-guard value — a below margin
                                   // re-admits the top-ring points)
    rec_prm.z_margin_above = 0.02;
    rec_prm.tolerance = box_cluster_tol_;
    rec_prm.min_points = box_cluster_min_points_;

    for (std::size_t ci = 0; ci < crops.size() && ci < anchors.size(); ++ci) {
      const auto & crop = crops[ci];
      if (!crop || crop->empty()) {continue;}
      auto raw_segs = extractBevLineSegments(crop, lp);
      if (raw_segs.empty()) {
        // two-face (L-shaped) view: the extractor rejects the fat component
        // by max_width, so no segment seed exists — seed from the ANCHOR
        // instead (the box stands just behind the tape) as a zero-length
        // virtual segment and let rect + per-face refine do the judging
        BevSegment vs{};
        vs.x0 = vs.x1 = anchors[ci].x;
        vs.y0 = vs.y1 = anchors[ci].y;
        vs.z_min = anchors[ci].z;
        vs.z_max = anchors[ci].z + 0.25f;
        raw_segs.push_back(vs);
        if (debug_gate_log_) {
          snprintf(dbg, sizeof(dbg), " [crop %zu pts -> anchor-seed]", crop->size());
          gate_dbg += dbg;
        }
      }
      for (const auto & rs : raw_segs) {
        const auto seg = refineBevSegment(rs, crop, rp);
        const double len = std::hypot(seg.x1 - seg.x0, seg.y1 - seg.y0);
        const double dir = std::atan2(seg.y1 - seg.y0, seg.x1 - seg.x0);
        // loose seed gate only: no box edge can measure LONGER than 16+tol
        // (the real judgment happens on the recovered cluster below)
        if (len > fit_prm_.len_a + fit_prm_.tol_a) {
          if (debug_gate_log_) {
            snprintf(dbg, sizeof(dbg), " [seed rej(long) len=%.3f]", len);
            gate_dbg += dbg;
          }
          continue;
        }
        const double scx = 0.5 * (seg.x0 + seg.x1);
        const double scy = 0.5 * (seg.y0 + seg.y1);
        // duplicate guard: the 16 and the 9 segment of ONE box recover the
        // same cluster — a seed inside an accepted detection's footprint
        // would only re-produce that box
        bool dup = false;
        for (const auto & d : dets) {
          if (std::hypot(d.center.x() - scx, d.center.y() - scy) < 0.12) {
            dup = true;
            break;
          }
        }
        if (dup) {continue;}

        // plate-style recover: re-cluster the gated crop around the seed —
        // restores box points the extractor's surviving cells did not carry
        const auto rec = recoverPlateCluster(
          crop, scx, scy, seg.z_min, seg.z_max, rec_prm);
        if (rec->empty()) {
          if (debug_gate_log_) {
            snprintf(dbg, sizeof(dbg), " [seed len=%.3f recover-empty]", len);
            gate_dbg += dbg;
          }
          continue;
        }
        float z_lo = 0.f, z_hi = 0.f;
        robustZBand(*rec, z_lo, z_hi);
        if (std::fabs((z_hi - z_lo) - fit_prm_.height) > fit_prm_.tol_h) {
          if (debug_gate_log_) {
            snprintf(dbg, sizeof(dbg), " [rec n=%zu rej(height) h=%.3f]",
              rec->size(), static_cast<double>(z_hi - z_lo));
            gate_dbg += dbg;
          }
          continue;
        }

        RectFit rect;
        if (!fitRectangle(*rec, 1.0, rect)) {continue;}
        if (rect.len_minor >= fit_prm_.degenerate_b) {
          // NOTE: no joint-rectangle size gate here. The rect only places
          // the seed edges; judgment is per-face on the REFINED lengths,
          // whose |l - target| <= tol check is its own cap (the refine
          // band's t-gate bounds what a wall can measure). A joint pre-cap
          // threw away anchor-seeded blobs before the near faces — which
          // are still the box — ever got measured (81 rejects/8 s live).
          // PER-FACE refine (plate machinery, per-edge): each near edge of
          // the rectangle seeds refineBevSegment against the recovered
          // cluster — the band gate pulls back in points the trims dropped
          // (recovering a grazing-shortened edge) and the MAD trim sheds
          // off-face noise. Each face is judged on ITS OWN refined length,
          // never on the joint bounding rectangle.
          const double ym = rect.yaw_major;
          const Eigen::Vector2d u(std::cos(ym), std::sin(ym));
          const Eigen::Vector2d v(-std::sin(ym), std::cos(ym));
          const double sv = (v.dot(rect.center) > 0.0) ? -1.0 : 1.0;
          const double su = (u.dot(rect.center) > 0.0) ? -1.0 : 1.0;
          const Eigen::Vector2d e16 = rect.center + sv * 0.5 * rect.len_minor * v;
          const Eigen::Vector2d e9 = rect.center + su * 0.5 * rect.len_major * u;
          // seed edges at the TARGET dimensions, not the measured ones: the
          // refine band then covers the full face from the start, so points
          // beyond a grazing-shortened measurement get pulled back in
          const double h16 = 0.5 * fit_prm_.len_a;
          const double h9 = 0.5 * fit_prm_.len_b;
          BevSegment s16{};
          s16.x0 = static_cast<float>(e16.x() - h16 * u.x());
          s16.y0 = static_cast<float>(e16.y() - h16 * u.y());
          s16.x1 = static_cast<float>(e16.x() + h16 * u.x());
          s16.y1 = static_cast<float>(e16.y() + h16 * u.y());
          s16.z_min = z_lo;
          s16.z_max = z_hi;
          BevSegment s9{};
          s9.x0 = static_cast<float>(e9.x() - h9 * v.x());
          s9.y0 = static_cast<float>(e9.y() - h9 * v.y());
          s9.x1 = static_cast<float>(e9.x() + h9 * v.x());
          s9.y1 = static_cast<float>(e9.y() + h9 * v.y());
          s9.z_min = z_lo;
          s9.z_max = z_hi;
          const auto r16 = refineBevSegment(s16, rec, rp);
          const double l16 = std::hypot(r16.x1 - r16.x0, r16.y1 - r16.y0);
          const double dir16 = std::atan2(r16.y1 - r16.y0, r16.x1 - r16.x0);
          // the MAJOR face is judged against BOTH gates: at a 9-face-
          // dominant view the rectangle's major axis IS the 9 face, and
          // pinning it to the 16 gate alone rejected every such frame
          double yn_major = 0.0;
          const int m_major =
            classifySegmentLength(l16, dir16, fit_prm_, yn_major);
          bool major_is16 = (m_major == 1);
          if (m_major == 2) {
            // lone ~9 on the major axis: could be a grazing-cut 16 face —
            // resolve against the confirmed track, or hold this frame
            double yr = 0.0;
            if (!resolveLone9(rect.center, dir16, yr)) {
              if (debug_gate_log_) {
                snprintf(dbg, sizeof(dbg),
                  " [rec n=%zu RECT hold(amb9) l=%.3f]", rec->size(), l16);
                gate_dbg += dbg;
              }
              continue;
            }
            if (axisDiff(yr, dir16 + M_PI_2) < 1e-6) {major_is16 = true;}
            yn_major = yr;
          }
          // 9 side. With the 16 face confirmed, the box's orthogonality
          // FIXES the 9 direction (16 yaw + 90 deg): measure only the
          // extent along that axis, excluding the 16-face inlier band — a
          // freely refit 9 segment swallowed corner points of the 16 face
          // and came out tilted (user-observed live)
          double l9 = 0.0, dir9 = 0.0;
          Eigen::Vector2d f9a = Eigen::Vector2d::Zero();
          Eigen::Vector2d f9b = Eigen::Vector2d::Zero();
          bool have9 = false;
          if (m_major == 1) {
            const Eigen::Vector2d m16(
              0.5 * (r16.x0 + r16.x1), 0.5 * (r16.y0 + r16.y1));
            have9 = measureAxisExtent(
              *rec, e9, dir16 + M_PI_2, rp.band, m16, dir16, rp.band,
              10, l9, f9a, f9b);
          } else {
            const auto r9 = refineBevSegment(s9, rec, rp);
            l9 = std::hypot(r9.x1 - r9.x0, r9.y1 - r9.y0);
            dir9 = std::atan2(r9.y1 - r9.y0, r9.x1 - r9.x0);
            f9a = Eigen::Vector2d(r9.x0, r9.y0);
            f9b = Eigen::Vector2d(r9.x1, r9.y1);
            have9 = true;
          }
          const bool ok9_minor =
            have9 && std::fabs(l9 - fit_prm_.len_b) <= fit_prm_.tol_b;
          if (m_major == 0 && !ok9_minor) {
            if (debug_gate_log_) {
              snprintf(dbg, sizeof(dbg),
                " [rec n=%zu RECT rej(face) l16=%.3f l9=%.3f]",
                rec->size(), l16, l9);
              gate_dbg += dbg;
            }
            continue;
          }
          RawDetection d;
          d.from_rect = true;
          d.gate = (major_is16 ? 1 : 0) |
            (((m_major == 2 && !major_is16) || ok9_minor) ? 2 : 0);
          d.yaw_normal = (m_major != 0) ? yn_major : dir9;
          d.center = rect.center;
          d.z_lo = z_lo;
          d.z_hi = z_hi;
          if (m_major != 0) {
            d.faces.push_back(
              {Eigen::Vector2d(r16.x0, r16.y0),
                Eigen::Vector2d(r16.x1, r16.y1), major_is16});
          }
          if (ok9_minor) {
            d.faces.push_back({f9a, f9b, false});
          }
          dets.push_back(d);
          if (debug_gate_log_) {
            snprintf(dbg, sizeof(dbg),
              " [rec n=%zu RECT ok l16=%.3f l9=%.3f m=%d%s]",
              rec->size(), l16, l9, m_major, ok9_minor ? " +9" : "");
            gate_dbg += dbg;
          }
          continue;
        }
        // rect degenerate -> only one face visible: judge the seed segment
        {
          // recovered cluster is still a single face: judge the refined
          // seed segment by its absolute length
          double yn = 0.0;
          int m = classifySegmentLength(len, dir, fit_prm_, yn);
          if (m == 0) {
            if (debug_gate_log_) {
              snprintf(dbg, sizeof(dbg), " [rec n=%zu SEG rej(len) len=%.3f]",
                rec->size(), len);
              gate_dbg += dbg;
            }
            continue;
          }
          Eigen::Vector2d mid(scx, scy);
          if (m == 2) {
            // lone ~9 cm segment: ambiguous with a grazing-cut 16 face —
            // resolve against the confirmed track, or hold this frame
            double yr = 0.0;
            if (!resolveLone9(mid, dir, yr)) {
              if (debug_gate_log_) {
                snprintf(dbg, sizeof(dbg),
                  " [rec n=%zu SEG hold(amb9) len=%.3f]", rec->size(), len);
                gate_dbg += dbg;
              }
              continue;
            }
            if (axisDiff(yr, dir + M_PI_2) < 1e-6) {m = 1;}
            yn = yr;
          }
          // the box centre sits BEHIND the visible face (away from the
          // sensor), offset by half the unseen dimension
          Eigen::Vector2d away(-std::sin(dir), std::cos(dir));
          if (away.dot(mid) < 0.0) {away = -away;}
          const double off = (m == 1) ? 0.5 * fit_prm_.len_b : 0.5 * fit_prm_.len_a;
          RawDetection d;
          d.from_rect = false;
          d.gate = m;  // 1 = 16 face seen, 2 = 9 face seen
          d.yaw_normal = yn;
          d.center = mid + away * off;
          d.z_lo = z_lo;
          d.z_hi = z_hi;
          d.faces.push_back(
            {Eigen::Vector2d(seg.x0, seg.y0), Eigen::Vector2d(seg.x1, seg.y1),
              m == 1});
          dets.push_back(d);
          if (debug_gate_log_) {
            snprintf(dbg, sizeof(dbg), " [rec n=%zu SEG ok len=%.3f face=%s]",
              rec->size(), len, m == 1 ? "16" : "9");
            gate_dbg += dbg;
          }
          continue;
        }
      }
    }

    // gate evidence: EVERY frame, unthrottled — a dropout frame's verdicts
    // with the measured numbers point at the killing gate directly
    if (debug_gate_log_) {
      RCLCPP_INFO(
        get_logger(), "gates:%s",
        gate_dbg.empty() ? " (no clusters/crops)" : gate_dbg.c_str());
    }

    // track the normal axis over frames (pi-fold yaw + CV prediction)
    std::vector<BevMeasurement> meas;
    meas.reserve(dets.size());
    for (const auto & d : dets) {
      BevMeasurement m;
      m.center = d.center;
      m.half = Eigen::Vector2d(0.5 * fit_prm_.len_b, 0.5 * fit_prm_.len_a);
      m.yaw = d.yaw_normal;
      m.z_min = d.z_lo;
      m.z_max = d.z_hi;
      meas.push_back(m);
    }
    tracker_.setParams(trk_prm_);
    const auto tracks = tracker_.update(meas, computeDt(msg->header));
    publishNormals(dets, tracks, msg->header);

    std::size_t n_rect = 0;
    for (const auto & d : dets) {if (d.from_rect) {++n_rect;}}
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "anchors: %zu (tape %zu raw %zu / %zu) | crop: %zu pts | "
      "det: %zu (rect %zu / seg %zu) | tracks: %zu",
      anchors.size(), band_union->size(), raw_anchors->size(), cloud->size(),
      crop_union->size(), dets.size(), n_rect, dets.size() - n_rect,
      tracks.size());
  }

  // a detected face drawn as a BEV line segment (green = 16, blue = 9)
  struct FaceLine
  {
    Eigen::Vector2d p0, p1;
    bool is16;
  };

  // per-frame detection with its provenance: which fitter produced it and
  // which absolute gate (16 / 9 side) vouched for it
  struct RawDetection
  {
    bool from_rect = true;
    int gate = 0;  // bit1 = 16 side matched, bit2 = 9 side matched
    double yaw_normal = 0.0;
    Eigen::Vector2d center = Eigen::Vector2d::Zero();
    float z_lo = 0.f, z_hi = 0.f;
    std::vector<FaceLine> faces;  // detected faces for the BEV display
  };

  static const char * gateLabel(bool from_rect, int gate)
  {
    if (from_rect) {
      return gate == 3 ? "R 16+9" : (gate == 1 ? "R 16" : "R 9");
    }
    return gate == 1 ? "S 16" : "S 9";
  }

  double computeDt(const std_msgs::msg::Header & header)
  {
    const double now = header.stamp.sec + header.stamp.nanosec * 1e-9;
    double dt = 0.1;
    if (last_stamp_ > 0.0 && now > last_stamp_) {dt = now - last_stamp_;}
    last_stamp_ = now;
    return dt;
  }

  static double axisDiff(double a, double b)  // axis (mod pi) difference
  {
    const double d = std::fabs(std::fmod(std::fabs(a - b), M_PI));
    return std::min(d, M_PI - d);
  }

  // A lone ~9 cm face is AMBIGUOUS: the true 9 side face and a grazing-cut
  // 16 face measure the same length, and guessing wrong draws blue on the
  // 16 structure and flips the normal 90 deg (user-observed). The two
  // interpretations differ by exactly 90 deg, so the nearest CONFIRMED
  // track's axis picks the right one; with no track the caller must HOLD
  // the frame (publish nothing) — the agreed defer-and-track policy.
  bool resolveLone9(const Eigen::Vector2d & c, double seg_dir, double & yaw_out)
  {
    const BevTrack * best = nullptr;
    double bd = trk_prm_.match_distance;
    for (const auto & t : tracker_.tracks()) {
      if (!t.confirmed) {continue;}
      const double dd = (t.center - c).norm();
      if (dd < bd) {bd = dd; best = &t;}
    }
    if (best == nullptr) {return false;}
    const double d_as9 = axisDiff(seg_dir, best->yaw);
    const double d_as16 = axisDiff(seg_dir + M_PI_2, best->yaw);
    yaw_out = (d_as9 <= d_as16) ? seg_dir : seg_dir + M_PI_2;
    return true;
  }

  void publishNormals(
    const std::vector<RawDetection> & dets,
    const std::vector<BevTrack> & tracks,
    const std_msgs::msg::Header & header)
  {
    visualization_msgs::msg::MarkerArray arr;
    visualization_msgs::msg::Marker clear;
    clear.header = header;
    clear.ns = "normal";
    clear.id = -1;
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    arr.markers.push_back(clear);

    auto makeArrow = [&header](const char * ns, int id, const Eigen::Vector2d & c,
        double z, double yaw, double len, double width,
        float cr, float cg, float cb) {
        visualization_msgs::msg::Marker m;
        m.header = header;
        m.ns = ns;
        m.id = id;
        m.type = visualization_msgs::msg::Marker::ARROW;
        m.action = visualization_msgs::msg::Marker::ADD;
        Eigen::Vector2d dir(std::cos(yaw), std::sin(yaw));
        if (dir.dot(c) > 0.0) {dir = -dir;}  // display sign: toward the sensor
        geometry_msgs::msg::Point p0, p1;
        p0.x = c.x(); p0.y = c.y(); p0.z = z;
        p1.x = c.x() + len * dir.x();
        p1.y = c.y() + len * dir.y();
        p1.z = z;
        m.points.push_back(p0);
        m.points.push_back(p1);
        m.scale.x = width;        // shaft diameter
        m.scale.y = width * 2.5;  // head diameter
        m.color.a = 1.0;
        m.color.r = cr; m.color.g = cg; m.color.b = cb;
        m.pose.orientation.w = 1.0;
        return m;
      };

    // detected faces as BEV line segments, plate-node style: 16 face green,
    // 9 face blue (LINE_LIST, one marker per colour)
    auto makeLines = [&header](const char * ns, float cr, float cg, float cb) {
        visualization_msgs::msg::Marker m;
        m.header = header;
        m.ns = ns;
        m.id = 0;
        m.type = visualization_msgs::msg::Marker::LINE_LIST;
        m.action = visualization_msgs::msg::Marker::ADD;
        m.scale.x = 0.03;
        m.color.a = 1.0;
        m.color.r = cr; m.color.g = cg; m.color.b = cb;
        m.pose.orientation.w = 1.0;
        return m;
      };
    auto face16 = makeLines("face16", 0.1f, 1.0f, 0.1f);  // green
    auto face9 = makeLines("face9", 0.1f, 0.3f, 1.0f);    // blue
    for (const auto & d : dets) {
      const double z = 0.5 * (d.z_lo + d.z_hi);
      for (const auto & fl : d.faces) {
        geometry_msgs::msg::Point p0, p1;
        p0.x = fl.p0.x(); p0.y = fl.p0.y(); p0.z = z;
        p1.x = fl.p1.x(); p1.y = fl.p1.y(); p1.z = z;
        auto & m = fl.is16 ? face16 : face9;
        m.points.push_back(p0);
        m.points.push_back(p1);
      }
    }
    if (!face16.points.empty()) {arr.markers.push_back(face16);}
    if (!face9.points.empty()) {arr.markers.push_back(face9);}

    for (std::size_t i = 0; i < dets.size(); ++i) {
      const auto & d = dets[i];
      const double z = 0.5 * (d.z_lo + d.z_hi);
      const bool has16 = (d.gate & 1) != 0;  // green: 16 side vouched; blue: 9 only
      arr.markers.push_back(
        makeArrow(d.from_rect ? "rect" : "seg", static_cast<int>(i),
          d.center, z, d.yaw_normal, 0.2, 0.008,
          0.1f, has16 ? 0.9f : 0.3f, has16 ? 0.2f : 1.0f));
      visualization_msgs::msg::Marker t;
      t.header = header;
      t.ns = "label";
      t.id = static_cast<int>(i);
      t.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      t.action = visualization_msgs::msg::Marker::ADD;
      t.pose.position.x = d.center.x();
      t.pose.position.y = d.center.y();
      t.pose.position.z = d.z_hi + 0.06;
      t.pose.orientation.w = 1.0;
      t.scale.z = 0.04;
      t.color.a = 1.0;
      t.color.r = 1.0; t.color.g = 1.0; t.color.b = 1.0;
      t.text = gateLabel(d.from_rect, d.gate);
      arr.markers.push_back(t);
    }
    // confirmed tracks: the stable output (thick red)
    for (const auto & t : tracks) {
      arr.markers.push_back(
        makeArrow("tracked", 1000 + t.id, t.center,
          0.5 * (t.z_min + t.z_max), t.yaw, 0.25, 0.015, 1.0f, 0.15f, 0.1f));
    }
    pub_normal_->publish(arr);
  }

  // one sphere per candidate anchor; DELETEALL first so stale spheres vanish
  void publishAnchorMarkers(
    const std::vector<Anchor> & anchors, const std_msgs::msg::Header & header)
  {
    visualization_msgs::msg::MarkerArray arr;
    visualization_msgs::msg::Marker clear;
    clear.header = header;
    clear.ns = "anchor";
    clear.id = -1;  // real spheres use ids >= 0 — avoid the (ns, id) collision
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    arr.markers.push_back(clear);
    for (std::size_t i = 0; i < anchors.size(); ++i) {
      visualization_msgs::msg::Marker m;
      m.header = header;
      m.ns = "anchor";
      m.id = static_cast<int>(i);
      m.type = visualization_msgs::msg::Marker::SPHERE;
      m.action = visualization_msgs::msg::Marker::ADD;
      m.pose.position.x = anchors[i].x;
      m.pose.position.y = anchors[i].y;
      m.pose.position.z = anchors[i].z;
      m.pose.orientation.w = 1.0;
      m.scale.x = m.scale.y = m.scale.z = 0.05;
      m.color.a = 1.0;
      m.color.r = 1.0; m.color.g = 0.6; m.color.b = 0.0;  // orange
      arr.markers.push_back(m);
    }
    pub_anchor_markers_->publish(arr);
  }

  std::string input_topic_;
  std::string scalar_field_;
  ElevationFilterParams elev_prm_;
  PreprocessParams pre_;
  double anchor_refl_min_ = 100.0;
  double anchor_denoise_tol_ = 0.08;      // cluster tolerance for the size gate (m)
  int anchor_denoise_min_points_ = 10;    // clusters smaller than this are strays
  int anchor_min_points_ = 5;             // fewer tape points -> no anchor this frame
  double anchor_z_percentile_ = 0.9;      // anchor z ~ tape top (robust, not max)
  BoxCropParams crop_prm_;
  BevDensityParams box_bev_;              // crop verticality gate (plane removal)
  double box_cluster_tol_ = 0.03;         // recover re-cluster tolerance (m),
                                          // same as the plate recover stage
  double box_recover_xy_half_ = 0.15;     // recover crop half-size around the
                                          // seed (m); must reach the box's far
                                          // face from an ANCHOR seed too
  int box_cluster_min_points_ = 10;
  double box_seg_max_width_ = 0.07;       // segment path: sliver allowance
  BoxFitParams fit_prm_;
  BevTrackerParams trk_prm_;
  BevTracker tracker_;
  double last_stamp_ = 0.0;
  bool debug_gate_log_ = false;  // per-frame gate verdict log (dropout hunt)
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_anchor_points_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_box_crop_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_anchor_markers_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_normal_;
  OnSetParametersCallbackHandle::SharedPtr param_cb_;
};

}  // namespace ouster_cluster

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ouster_cluster::BoxDetectNode>());
  rclcpp::shutdown();
  return 0;
}
