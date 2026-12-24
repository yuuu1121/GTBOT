// Step-block detector: organized ring edges, tape candidates and shared-yaw fit.
#include <map>
#include <algorithm>
#include <cmath>
#include <chrono>
#include <cstdio>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include <deque>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include "ouster_cluster/agent_imu.hpp"
#include "ouster_cluster/imu_leveling.hpp"
#include "ouster_cluster/step_block_output.hpp"
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <pcl_conversions/pcl_conversions.h>

#include "ouster_cluster/step_block_kf.hpp"
#include "ouster_cluster/step_block_photo.hpp"
#include "ouster_cluster/step_block_scan.hpp"

namespace ouster_cluster
{

class StepBlockNode : public rclcpp::Node
{
public:
  StepBlockNode()
  : Node("step_block_node")
  {
    input_topic_ = declare_parameter("input_topic", std::string("/ouster/points"));
    prm_.anchor_refl_min = declare_parameter("anchor_refl_min", prm_.anchor_refl_min);
    prm_.anchor_cluster_tol = declare_parameter("anchor_cluster_tol", prm_.anchor_cluster_tol);
    prm_.anchor_z_percentile = declare_parameter("anchor_z_percentile", prm_.anchor_z_percentile);
    prm_.roi_half = declare_parameter("roi_half", prm_.roi_half);
    prm_.roi_range_behind = declare_parameter("roi_range_behind", prm_.roi_range_behind);
    prm_.roi_range_depth = declare_parameter("roi_range_depth", prm_.roi_range_depth);
    prm_.roi_z_cap = declare_parameter("roi_z_cap", prm_.roi_z_cap);
    prm_.edge_tau = declare_parameter("edge_tau", prm_.edge_tau);
    prm_.prior_gate_xy = declare_parameter("prior_gate_xy", prm_.prior_gate_xy);
    prm_.warm_rms_ok = declare_parameter("warm_rms_ok", prm_.warm_rms_ok);
    // h70 target defaults (70/70 mm); the struct defaults stay v3 for the synthetic tests.
    prm_.low_h = declare_parameter("low_h", 0.07);
    prm_.up_h = declare_parameter("up_h", 0.07);
    prm_.low_side = declare_parameter("low_side", prm_.low_side);
    prm_.up_side = declare_parameter("up_side", prm_.up_side);
    prm_.trim = declare_parameter("trim", prm_.trim);
    prm_.fit_cap = declare_parameter("fit_cap", prm_.fit_cap);
    prm_.label_min_margin_deg = declare_parameter("label_min_margin_deg", prm_.label_min_margin_deg);
    prm_.max_fit_rms = declare_parameter("max_fit_rms", prm_.max_fit_rms);
    prm_.gate_low_width_min = declare_parameter("gate_low_width_min", prm_.gate_low_width_min);
    prm_.gate_tape_r2_min = declare_parameter("gate_tape_r2_min", prm_.gate_tape_r2_min);
    prm_.gate_low_width_max = declare_parameter("gate_low_width_max", prm_.gate_low_width_max);
    prm_.gate_width_ratio_min = declare_parameter("gate_width_ratio_min", prm_.gate_width_ratio_min);
    prm_.gate_width_ratio_max = declare_parameter("gate_width_ratio_max", prm_.gate_width_ratio_max);
    prm_.pin_inside = declare_parameter("pin_inside", prm_.pin_inside);
    prm_.zbase_pin_enable = declare_parameter("zbase_pin_enable", prm_.zbase_pin_enable);
    prm_.band_split_rings = declare_parameter("band_split_rings", prm_.band_split_rings);
    prm_.ring_narrow_ratio = declare_parameter("ring_narrow_ratio", prm_.ring_narrow_ratio);
    prm_.lower_footprint_tol = declare_parameter("lower_footprint_tol", prm_.lower_footprint_tol);
    prm_.upper_outline_tol = declare_parameter("upper_outline_tol", prm_.upper_outline_tol);
    prm_.tape_pitch_split = declare_parameter("tape_pitch_split", prm_.tape_pitch_split);
    prm_.tape_pitch_max_range = declare_parameter("tape_pitch_max_range", prm_.tape_pitch_max_range);
    prm_.tape_strip_depth = declare_parameter("tape_strip_depth", prm_.tape_strip_depth);
    prm_.ring_stray_gap = declare_parameter("ring_stray_gap", prm_.ring_stray_gap);
    prm_.upper_ring_width_max = declare_parameter("upper_ring_width_max", prm_.upper_ring_width_max);
    prm_.gate_offset_min = declare_parameter("gate_offset_min", prm_.gate_offset_min);
    prm_.tape_gap_refl_max = declare_parameter("tape_gap_refl_max", prm_.tape_gap_refl_max);
    prm_.gate_offset_max = declare_parameter("gate_offset_max", prm_.gate_offset_max);
    prm_.roi_half_near = declare_parameter("roi_half_near", prm_.roi_half_near);
    prm_.roi_near_range = declare_parameter("roi_near_range", prm_.roi_near_range);
    prm_.tape_overlap = declare_parameter("tape_overlap", prm_.tape_overlap);
    prm_.anchor_min_points = declare_parameter("anchor_min_points", prm_.anchor_min_points);
    prm_.edge_mode = declare_parameter("edge_mode", prm_.edge_mode);
    prm_.prior_max_age = declare_parameter("prior_max_age", prm_.prior_max_age);
    prm_.zbase_lock_frames = declare_parameter("zbase_lock_frames", prm_.zbase_lock_frames);
    prm_.zbase_lock_max_age = declare_parameter("zbase_lock_max_age", prm_.zbase_lock_max_age);
    prm_.min_above_pts = declare_parameter("min_above_pts", prm_.min_above_pts);
    prm_.min_low_pts = declare_parameter("min_low_pts", prm_.min_low_pts);
    prm_.min_up_pts = declare_parameter("min_up_pts", prm_.min_up_pts);
    prm_.preprocess.max_range = declare_parameter("preprocess_max_range", prm_.preprocess.max_range);
    prm_.preprocess.z_min = declare_parameter("preprocess_z_min", prm_.preprocess.z_min);
    prm_.preprocess.z_max = declare_parameter("preprocess_z_max", prm_.preprocess.z_max);
    prm_.preprocess.voxel_leaf = declare_parameter("preprocess_voxel_leaf", prm_.preprocess.voxel_leaf);
    model_stl_ = declare_parameter("model_stl", ament_index_cpp::get_package_share_directory("ouster_cluster") + "/models/StepBlockTarget_assem1.STL");
    icp_enable_ = declare_parameter("icp_enable", true);
    kf_enable_ = declare_parameter("kf_enable", true);
    photo_prm_.enable = declare_parameter("photo_yaw_enable", photo_prm_.enable);
    photo_prm_.min_face_cols = declare_parameter("photo_min_face_cols", photo_prm_.min_face_cols);
    photo_prm_.power = declare_parameter("photo_power", photo_prm_.power);
    photo_prm_.sigma_col = declare_parameter("photo_sigma_col", photo_prm_.sigma_col);
    photo_prm_.noise = declare_parameter("photo_noise", photo_prm_.noise);
    photo_prm_.contrast_sigma = declare_parameter("photo_contrast_sigma", photo_prm_.contrast_sigma);
    photo_prm_.trim_cols = declare_parameter("photo_trim_cols", photo_prm_.trim_cols);
    photo_prm_.band_lo_mm = declare_parameter("photo_band_lo_mm", photo_prm_.band_lo_mm);
    photo_prm_.band_hi_mm = declare_parameter("photo_band_hi_mm", photo_prm_.band_hi_mm);
    photo_prm_.yaw_sigma_deg = declare_parameter("photo_yaw_sigma_deg", photo_prm_.yaw_sigma_deg);
    if (!photo_prm_.valid()) {throw std::invalid_argument("invalid photo yaw parameters");}

    kf_prm_.accel_std = declare_parameter("kf_accel_std", kf_prm_.accel_std);
    kf_prm_.alpha_std = declare_parameter("kf_alpha_std", kf_prm_.alpha_std);
    kf_prm_.imu_rate_bias_std = declare_parameter("kf_imu_rate_bias_std", kf_prm_.imu_rate_bias_std);
    kf_prm_.agent_rate_bias_std = declare_parameter("kf_agent_rate_bias_std", kf_prm_.agent_rate_bias_std);
    kf_prm_.ego_rotation = declare_parameter("kf_ego_rotation", kf_prm_.ego_rotation);
    kf_prm_.accel_std_min = declare_parameter("kf_accel_std_min", kf_prm_.accel_std_min);
    kf_prm_.admission_alpha_std = declare_parameter("kf_admission_alpha_std", kf_prm_.admission_alpha_std);
    kf_prm_.alpha_std_min = declare_parameter("kf_alpha_std_min", kf_prm_.alpha_std_min);
    kf_prm_.position_floor = declare_parameter("kf_position_floor", kf_prm_.position_floor);
    kf_prm_.yaw_floor_deg = declare_parameter("kf_yaw_floor_deg", kf_prm_.yaw_floor_deg);
    kf_prm_.z_tau_s = declare_parameter("kf_z_tau_s", kf_prm_.z_tau_s);
    kf_prm_.tilt_tau_s = declare_parameter("kf_tilt_tau_s", kf_prm_.tilt_tau_s);
    quadrant_hold_frames_ = declare_parameter("quadrant_hold_frames", quadrant_hold_frames_);
    // Multi-target tracking. All four are fixed at start-up (the per-target topics are created here).
    max_targets_ = std::clamp<int>(declare_parameter("max_targets", max_targets_), 1, 16);
    track_confirm_frames_ = std::max<int>(1, declare_parameter("track_confirm_frames", track_confirm_frames_));
    track_drop_frames_ = std::max<int>(1, declare_parameter("track_drop_frames", track_drop_frames_));
    track_min_separation_ = declare_parameter("track_min_separation", track_min_separation_);
    track_id_recheck_range_ = declare_parameter("track_id_recheck_range", track_id_recheck_range_);   // this one may change while running
    kf_prm_.gate_chi2 = declare_parameter("kf_gate_chi2", kf_prm_.gate_chi2);
    kf_prm_.reset_frames = declare_parameter("kf_reset_frames", kf_prm_.reset_frames);
    if (!kf_prm_.valid()) {throw std::invalid_argument("invalid KF noise/gate/reset parameters");}

    icp_prm_.beam_origin_offset = declare_parameter("beam_origin_offset", icp_prm_.beam_origin_offset);
    icp_prm_.sigma_r = declare_parameter("sigma_r", icp_prm_.sigma_r);
    icp_prm_.angular_floor_deg = declare_parameter("angular_floor_deg", icp_prm_.angular_floor_deg);
    icp_prm_.surface_floor = declare_parameter("surface_floor", icp_prm_.surface_floor);
    icp_prm_.gate_range = declare_parameter("gate_range", icp_prm_.gate_range);
    icp_prm_.huber_delta = declare_parameter("huber_delta", icp_prm_.huber_delta);
    icp_prm_.sigma_r_incidence_exp = declare_parameter("sigma_r_incidence_exp", icp_prm_.sigma_r_incidence_exp);
    icp_prm_.max_incidence_deg = declare_parameter("max_incidence_deg", icp_prm_.max_incidence_deg);
    icp_prm_.grazing_soft_deg = declare_parameter("grazing_soft_deg", icp_prm_.grazing_soft_deg);
    icp_prm_.grazing_soft_gain = declare_parameter("grazing_soft_gain", icp_prm_.grazing_soft_gain);
    icp_prm_.cov_model = declare_parameter("icp_cov_model", icp_prm_.cov_model);
    icp_prm_.edge_weight_L = declare_parameter("edge_weight_L", icp_prm_.edge_weight_L);
    icp_prm_.edge_lambda_sil = declare_parameter("edge_lambda_sil", icp_prm_.edge_lambda_sil);
    icp_prm_.edge_lambda_cor = declare_parameter("edge_lambda_cor", icp_prm_.edge_lambda_cor);
    icp_prm_.edge_lambda_row = declare_parameter("edge_lambda_row", icp_prm_.edge_lambda_row);
    icp_prm_.edge_L_row = declare_parameter("edge_L_row", icp_prm_.edge_L_row);
    icp_prm_.edge_alpha0_deg = declare_parameter("edge_alpha0_deg", icp_prm_.edge_alpha0_deg);
    icp_prm_.collect_diagnostics = icp_prm_.edge_weight_L > 0;  // per-hit sigma scale for /step_block/icp_hits intensity
    warnEdgeOverridesGrazing();
    icp_prm_.tilt_process_std_deg = declare_parameter("tilt_process_std_deg", icp_prm_.tilt_process_std_deg);
    icp_prm_.silhouette_gate = declare_parameter("silhouette_gate", icp_prm_.silhouette_gate);
    icp_prm_.yaw_info_min = declare_parameter("yaw_info_min", icp_prm_.yaw_info_min);
    icp_prm_.silhouette_enable = declare_parameter("icp_silhouette", icp_prm_.silhouette_enable);
    icp_prm_.silhouette_always_on = declare_parameter("icp_silhouette_always_on", icp_prm_.silhouette_always_on);
    icp_prm_.bracket_gate_mode = declare_parameter("bracket_gate_mode", icp_prm_.bracket_gate_mode);
    icp_prm_.bracket_hinge_penalty = declare_parameter("bracket_hinge_penalty", icp_prm_.bracket_hinge_penalty);
    icp_prm_.extent_enable = declare_parameter("extent_term", icp_prm_.extent_enable);
    icp_prm_.tilt_mode = declare_parameter("tilt_mode", icp_prm_.tilt_mode);
    if (icp_prm_.tilt_mode != "estimate" && icp_prm_.tilt_mode != "frozen") {
      throw std::invalid_argument("tilt_mode must be estimate or frozen");
    }
    icp_prm_.quadrant_mode = declare_parameter("quadrant_mode", icp_prm_.quadrant_mode);
    if (icp_prm_.quadrant_mode != "detector" && icp_prm_.quadrant_mode != "cost") {
      throw std::invalid_argument("quadrant_mode must be detector or cost");
    }
    icp_prm_.support_tilt_enable = declare_parameter("support_tilt_enable", icp_prm_.support_tilt_enable);
    icp_prm_.support_tilt_std_deg = declare_parameter("support_tilt_std_deg", icp_prm_.support_tilt_std_deg);
    icp_prm_.support_tilt_limit_deg = declare_parameter("support_tilt_limit_deg", icp_prm_.support_tilt_limit_deg);
    icp_prm_.ambiguity_margin = declare_parameter("ambiguity_margin", icp_prm_.ambiguity_margin);
    icp_prm_.min_hits = declare_parameter("min_hits", icp_prm_.min_hits);
    icp_prm_.max_iter = declare_parameter("max_iter", icp_prm_.max_iter);
    icp_prm_.threads = std::clamp<int64_t>(declare_parameter<int64_t>("icp_threads", icp_prm_.threads), 1, 4);
    mesh_ = loadBinaryStl(model_stl_); fit_faces_ = selectFitFaces(mesh_);
    RCLCPP_INFO(get_logger(), "ICP mesh triangles=%zu fit=%zu", mesh_.a.size(), fit_faces_.size());
    timing_log_ = declare_parameter("timing_log", false);
    debug_gate_log_ = declare_parameter("debug_gate_log", false);
    param_cb_ = add_on_set_parameters_callback(
      std::bind(&StepBlockNode::onSetParams, this, std::placeholders::_1));
    rcl_interfaces::msg::ParameterDescriptor startup_only;
    startup_only.read_only = true;
    output_frame_ = declare_parameter("output_frame", std::string("raw"), startup_only);
    // Frame the results are published in: turned by output_yaw_deg about z from the lidar frame and
    // labelled output_frame_id (empty: the cloud's own frame). Detection itself stays in the lidar frame.
    output_yaw_ = declare_parameter("output_yaw_deg", 0.0, startup_only) * M_PI / 180.0;
    output_frame_id_ = declare_parameter("output_frame_id", std::string(), startup_only);
    if (output_frame_ != "raw" && output_frame_ != "leveled") {
      throw std::invalid_argument("output_frame must be raw or leveled");
    }
    imu_level_time_offset_ = declare_parameter("imu_level_time_offset_s", 0.05, startup_only);
    imu_level_kf_accel_std_ = declare_parameter("imu_level_kf_accel_std", 2.0, startup_only);
    imu_level_enable_ = declare_parameter("imu_level_enable", true, startup_only);
    const double tau = declare_parameter("imu_level_tau_s", 2.0, startup_only);
    imu_level_max_age_ = declare_parameter("imu_level_max_age_s", 0.5, startup_only);
    const auto imu_topic = declare_parameter("imu_topic", std::string("/ouster/imu"), startup_only);
    if (!std::isfinite(tau) || tau < 0 || !std::isfinite(imu_level_max_age_) || imu_level_max_age_ <= 0 ||
      !std::isfinite(imu_level_time_offset_) || imu_level_time_offset_ < 0 || imu_level_time_offset_ > imu_level_max_age_ ||
      !std::isfinite(imu_level_kf_accel_std_) || imu_level_kf_accel_std_ < 0) {
      throw std::invalid_argument("IMU tau/accel must be nonnegative; 0 <= offset <= positive max age");
    }
    level_filter_ = ImuLevelFilter(tau, imu_level_max_age_);
    RCLCPP_INFO(get_logger(), "IMU metadata pending: using Ouster default imu->lidar diag(-1,-1,1)");
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(imu_topic, rclcpp::SensorDataQoS().keep_last(50),
      [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) {
        level_filter_.add(*msg); last_imu_received_ = std::chrono::steady_clock::now(); have_imu_ = true;
      });
    metadata_sub_ = create_subscription<std_msgs::msg::String>("/ouster/metadata", rclcpp::QoS(1).reliable().transient_local(),
      [this](std_msgs::msg::String::ConstSharedPtr msg) {
        if (level_filter_.metadata(msg->data)) {
          RCLCPP_INFO(get_logger(), "IMU metadata rotation loaded");
        } else {RCLCPP_WARN(get_logger(), "IMU metadata transforms invalid; retaining previous/default rotation");}
      });
    // The target robot's own IMU (filtered orientation, e.g. /agent1/imu/data_filtered). Its yaw
    // rate goes into the KF prediction of the track that is that agent (see agent_yaw_rate_ in onCloud).
    // Empty: not used. Stamps are that robot's clock, so both must follow the same chrony server.
    const auto agent_imu_topic = declare_parameter("agent_imu_topic", std::string(), startup_only);
    agent_imu_max_gap_ = declare_parameter("agent_imu_max_gap_s", 0.1, startup_only);
    if (!std::isfinite(agent_imu_max_gap_) || agent_imu_max_gap_ <= 0) {
      throw std::invalid_argument("agent_imu_max_gap_s must be positive");
    }
    // Never fewer than two: a band read as agent 2 looks up the second even where one target is tracked.
    agent_yaws_.assign(std::max(2, max_targets_), AgentYawHistory(agent_imu_max_gap_));
    agent_rates_.assign(agent_yaws_.size(), std::numeric_limits<double>::quiet_NaN());
    agent_rate_seen_.assign(agent_yaws_.size(), false);
    // While the agent IMU is in use: an ICP yaw further than this from the gyro-carried median of
    // the last 3 s is not given to the KF (position still is). 0: off.
    agent_yaw_outlier_deg_ = declare_parameter("agent_yaw_outlier_deg", 4.0, startup_only);
    if (!std::isfinite(agent_yaw_outlier_deg_) || agent_yaw_outlier_deg_ < 0) {
      throw std::invalid_argument("agent_yaw_outlier_deg must be >= 0");
    }
    // While the agent IMU is in use: the facing (which quarter turn) of every ICP yaw is taken from
    // the heading the gyros carry instead of from the ICP itself. See QuadrantAnchor.
    agent_quadrant_anchor_ = declare_parameter("agent_quadrant_anchor", false, startup_only);
    if (!agent_imu_topic.empty()) {
      // One IMU per agent: the topic names agent 1's, and "agent1" in it is rewritten for the others.
      // A topic without "agent1" serves agent 1 alone. Which track is which agent: Track::id_votes.
      const auto at = agent_imu_topic.find("agent1");
      for (int slot = 0; slot < (at == std::string::npos ? 1 : max_targets_); ++slot) {
        auto topic = agent_imu_topic;
        if (slot > 0) {topic.replace(at, 6, "agent" + std::to_string(slot + 1));}
        agent_imu_subs_.push_back(create_subscription<sensor_msgs::msg::Imu>(topic, rclcpp::SensorDataQoS().keep_last(50),
          [this, slot](sensor_msgs::msg::Imu::ConstSharedPtr msg) {
            agent_yaws_[slot].add(imuStamp(msg->header.stamp), msg->orientation.x, msg->orientation.y,
              msg->orientation.z, msg->orientation.w);
          }));
        RCLCPP_INFO(get_logger(), "agent %d IMU: %s", slot + 1, topic.c_str());
      }
    }
    level_pub_ = create_publisher<geometry_msgs::msg::Vector3Stamped>("/step_block/level", 10);
    imu_watchdog_ = create_wall_timer(std::chrono::milliseconds(200), [this]() {
      if (imu_level_enable_ && have_imu_ &&
        std::chrono::duration<double>(std::chrono::steady_clock::now() - last_imu_received_).count() > imu_level_max_age_) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "IMU stale: leveling unavailable; raw-cloud fallback");
      }
    });
    subscribe();
    const auto qos = rclcpp::SensorDataQoS();
    pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/step_block/pose", 10);
    icp_pose_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/step_block/pose_icp", 10);
    kf_pose_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/step_block/pose_kf", rclcpp::QoS(10).reliable());
    kf_twist_pub_ = create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>(
      "/step_block/twist_kf", rclcpp::QoS(10).reliable());
    icp_hits_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/step_block/icp_hits", qos);
    tape_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/step_block/tape", qos);
    lower_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/step_block/lower", qos);
    upper_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/step_block/upper", qos);
    edges_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/step_block/edges", qos);
    markers_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/step_block/markers", 10);
    // One fixed set of topics per target slot; a target keeps its slot for as long as it is tracked.
    // The un-numbered /step_block/pose* topics above carry the primary target (lowest confirmed slot).
    for (int slot = 0; slot < max_targets_; ++slot) {
      const std::string base = "/step_block/agent_" + std::to_string(slot + 1);    // agents are numbered from 1
      slot_pose_pubs_.push_back(create_publisher<geometry_msgs::msg::PoseStamped>(base + "/pose", 10));
      slot_icp_pubs_.push_back(create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(base + "/pose_icp", 10));
      slot_kf_pose_pubs_.push_back(create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
          base + "/pose_kf", rclcpp::QoS(10).reliable()));
      slot_kf_twist_pubs_.push_back(create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>(
          base + "/twist_kf", rclcpp::QoS(10).reliable()));
    }
    RCLCPP_INFO(get_logger(), "step_block_node up. input=%s", input_topic_.c_str());
  }

private:
  void subscribe()
  {
    // Odometry of the frame the results are published in (output_frame_id / output_yaw_deg), e.g.
    // /rko_lio/odom. Empty: the filter knows the sensor's own motion only from the gyro (rotation).
    ego_odom_topic_ = declare_parameter("ego_odom_topic", std::string());
    kf_xy_yaw_pivot_ = declare_parameter("kf_xy_yaw_pivot", kf_xy_yaw_pivot_);
    kf_ego_accel_std_ = declare_parameter("kf_ego_accel_std", kf_ego_accel_std_);   // [m/s^2] 0: as without odometry
    if (!ego_odom_topic_.empty()) {
      ego_sub_ = create_subscription<nav_msgs::msg::Odometry>(ego_odom_topic_, rclcpp::QoS(50),
        [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
          const auto & q = m->pose.pose.orientation; const auto & p = m->pose.pose.position;
          EgoPose e;
          e.stamp = m->header.stamp.sec + m->header.stamp.nanosec * 1e-9;
          e.x = p.x; e.y = p.y;
          e.yaw = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
          if (!ego_poses_.empty() && e.stamp <= ego_poses_.back().stamp) {ego_poses_.clear();}   // restarted
          ego_poses_.push_back(e);
          while (ego_poses_.size() > 40) {ego_poses_.pop_front();}
        });
    }
    sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      input_topic_, rclcpp::SensorDataQoS(),
      std::bind(&StepBlockNode::onCloud, this, std::placeholders::_1));
  }

  void warnEdgeOverridesGrazing()
  {
    if (icp_prm_.edge_weight_L > 0 && icp_prm_.grazing_soft_deg > 0) {
      RCLCPP_WARN_ONCE(get_logger(), "edge_weight_L>0 overrides grazing_soft_deg/gain (ignored)");
    }
  }

  rcl_interfaces::msg::SetParametersResult onSetParams(
    const std::vector<rclcpp::Parameter> & params)
  {
    auto kf_params = kf_prm_;
    auto photo_params = photo_prm_;
    for (const auto & p : params) {
      const auto & n = p.get_name();
      if (n == "photo_yaw_enable") {photo_params.enable = p.as_bool();}
      if (n == "photo_min_face_cols") {photo_params.min_face_cols = static_cast<int>(p.as_int());}
      if (n == "photo_power") {photo_params.power = p.as_double();}
      if (n == "photo_sigma_col") {photo_params.sigma_col = p.as_double();}
      if (n == "photo_noise") {photo_params.noise = p.as_double();}
      if (n == "photo_contrast_sigma") {photo_params.contrast_sigma = p.as_double();}
      if (n == "photo_trim_cols") {photo_params.trim_cols = static_cast<int>(p.as_int());}
      if (n == "photo_band_lo_mm") {photo_params.band_lo_mm = p.as_double();}
      if (n == "photo_band_hi_mm") {photo_params.band_hi_mm = p.as_double();}
      if (n == "photo_yaw_sigma_deg") {photo_params.yaw_sigma_deg = p.as_double();}
      if (n == "kf_accel_std") {kf_params.accel_std = p.as_double();}
      else if (n == "kf_alpha_std") {kf_params.alpha_std = p.as_double();}
      else if (n == "kf_imu_rate_bias_std") {kf_params.imu_rate_bias_std = p.as_double();}
      else if (n == "kf_agent_rate_bias_std") {kf_params.agent_rate_bias_std = p.as_double();}
      else if (n == "kf_ego_rotation") {kf_params.ego_rotation = p.as_bool();}
      else if (n == "kf_xy_yaw_pivot") {kf_xy_yaw_pivot_ = p.as_bool();}
      else if (n == "kf_ego_accel_std") {kf_ego_accel_std_ = std::max(0.0, p.as_double());}
      else if (n == "kf_accel_std_min") {kf_params.accel_std_min = p.as_double();}
      else if (n == "kf_admission_alpha_std") {kf_params.admission_alpha_std = p.as_double();}
      else if (n == "kf_alpha_std_min") {kf_params.alpha_std_min = p.as_double();}
      else if (n == "kf_position_floor") {kf_params.position_floor = p.as_double();}
      else if (n == "kf_z_tau_s") {kf_params.z_tau_s = p.as_double();}
      else if (n == "kf_tilt_tau_s") {kf_params.tilt_tau_s = p.as_double();}
      else if (n == "kf_yaw_floor_deg") {kf_params.yaw_floor_deg = p.as_double();}
      else if (n == "kf_gate_chi2") {kf_params.gate_chi2 = p.as_double();}
      else if (n == "kf_reset_frames") {kf_params.reset_frames = static_cast<int>(p.as_int());}
    }
    if (!photo_params.valid()) {
      rcl_interfaces::msg::SetParametersResult failure; failure.successful = false;
      failure.reason = "invalid photo yaw parameters"; return failure;
    }
    if (!kf_params.valid()) {
      rcl_interfaces::msg::SetParametersResult failure; failure.successful = false;
      failure.reason = "KF requires finite 0 <= min <= max noise, positive gate and reset_frames";
      return failure;
    }
    for (const auto & p : params) {
      if (p.get_name() == "tilt_mode" && p.as_string() != "estimate" && p.as_string() != "frozen") {
        rcl_interfaces::msg::SetParametersResult failure; failure.successful = false;
        failure.reason = "tilt_mode must be estimate or frozen"; return failure;
      }
      if (p.get_name() == "quadrant_mode" && p.as_string() != "detector" && p.as_string() != "cost") {
        rcl_interfaces::msg::SetParametersResult failure; failure.successful = false;
        failure.reason = "quadrant_mode must be detector or cost"; return failure;
      }
    }
    for (const auto & p : params) {
      const auto & n = p.get_name();
      if (n == "input_topic") {
        input_topic_ = p.as_string();
        subscribe();
        resetTracking();
      }
      else if (n == "anchor_refl_min") {prm_.anchor_refl_min = p.as_double();}
      else if (n == "anchor_cluster_tol") {prm_.anchor_cluster_tol = p.as_double();}
      else if (n == "anchor_z_percentile") {prm_.anchor_z_percentile = p.as_double();}
      else if (n == "roi_half") {prm_.roi_half = p.as_double();}
      else if (n == "roi_range_behind") {prm_.roi_range_behind = p.as_double();}
      else if (n == "roi_range_depth") {prm_.roi_range_depth = p.as_double();}
      else if (n == "roi_z_cap") {prm_.roi_z_cap = p.as_double();}
      else if (n == "edge_tau") {prm_.edge_tau = p.as_double();}
      else if (n == "prior_gate_xy") {prm_.prior_gate_xy = p.as_double();}
      else if (n == "warm_rms_ok") {prm_.warm_rms_ok = p.as_double();}
      else if (n == "low_h") {prm_.low_h = p.as_double();}
      else if (n == "up_h") {prm_.up_h = p.as_double();}
      else if (n == "low_side") {prm_.low_side = p.as_double();}
      else if (n == "up_side") {prm_.up_side = p.as_double();}
      else if (n == "trim") {prm_.trim = p.as_double();}
      else if (n == "fit_cap") {prm_.fit_cap = p.as_double();}
      else if (n == "label_min_margin_deg") {prm_.label_min_margin_deg = p.as_double();}
      else if (n == "max_fit_rms") {prm_.max_fit_rms = p.as_double();}
      else if (n == "gate_low_width_min") {prm_.gate_low_width_min = p.as_double();}
      else if (n == "gate_tape_r2_min") {prm_.gate_tape_r2_min = p.as_double();}
      else if (n == "gate_low_width_max") {prm_.gate_low_width_max = p.as_double();}
      else if (n == "gate_width_ratio_min") {prm_.gate_width_ratio_min = p.as_double();}
      else if (n == "gate_width_ratio_max") {prm_.gate_width_ratio_max = p.as_double();}
      else if (n == "pin_inside") {prm_.pin_inside = p.as_double();}
      else if (n == "zbase_pin_enable") {prm_.zbase_pin_enable = p.as_bool();}
      else if (n == "band_split_rings") {prm_.band_split_rings = p.as_bool();}
      else if (n == "ring_narrow_ratio") {prm_.ring_narrow_ratio = p.as_double();}
      else if (n == "lower_footprint_tol") {prm_.lower_footprint_tol = p.as_double();}
      else if (n == "upper_outline_tol") {prm_.upper_outline_tol = p.as_double();}
      else if (n == "tape_pitch_split") {prm_.tape_pitch_split = p.as_double();}
      else if (n == "tape_pitch_max_range") {prm_.tape_pitch_max_range = p.as_double();}
      else if (n == "tape_strip_depth") {prm_.tape_strip_depth = p.as_double();}
      else if (n == "track_id_recheck_range") {track_id_recheck_range_ = p.as_double();}
      else if (n == "ring_stray_gap") {prm_.ring_stray_gap = p.as_double();}
      else if (n == "upper_ring_width_max") {prm_.upper_ring_width_max = p.as_double();}
      else if (n == "gate_offset_min") {prm_.gate_offset_min = p.as_double();}
      else if (n == "tape_gap_refl_max") {prm_.tape_gap_refl_max = p.as_double();}
      else if (n == "gate_offset_max") {prm_.gate_offset_max = p.as_double();}
      else if (n == "roi_half_near") {prm_.roi_half_near = p.as_double();}
      else if (n == "roi_near_range") {prm_.roi_near_range = p.as_double();}
      else if (n == "tape_overlap") {prm_.tape_overlap = p.as_double();}
      else if (n == "anchor_min_points") {prm_.anchor_min_points = static_cast<int>(p.as_int());}
      else if (n == "edge_mode") {prm_.edge_mode = static_cast<int>(p.as_int());}
      else if (n == "prior_max_age") {prm_.prior_max_age = static_cast<int>(p.as_int());}
      else if (n == "zbase_lock_frames") {prm_.zbase_lock_frames = static_cast<int>(p.as_int());}
      else if (n == "zbase_lock_max_age") {prm_.zbase_lock_max_age = static_cast<int>(p.as_int());}
      else if (n == "min_above_pts") {prm_.min_above_pts = static_cast<int>(p.as_int());}
      else if (n == "min_low_pts") {prm_.min_low_pts = static_cast<int>(p.as_int());}
      else if (n == "min_up_pts") {prm_.min_up_pts = static_cast<int>(p.as_int());}
      else if (n == "preprocess_max_range") {prm_.preprocess.max_range = p.as_double();}
      else if (n == "preprocess_z_min") {prm_.preprocess.z_min = p.as_double();}
      else if (n == "preprocess_z_max") {prm_.preprocess.z_max = p.as_double();}
      else if (n == "preprocess_voxel_leaf") {prm_.preprocess.voxel_leaf = p.as_double();}
      else if (n == "beam_origin_offset") {icp_prm_.beam_origin_offset = p.as_double();}
      else if (n == "sigma_r") {icp_prm_.sigma_r = p.as_double();}
      else if (n == "angular_floor_deg") {icp_prm_.angular_floor_deg = p.as_double();}
      else if (n == "surface_floor") {icp_prm_.surface_floor = p.as_double();}
      else if (n == "gate_range") {icp_prm_.gate_range = p.as_double();}
      else if (n == "huber_delta") {icp_prm_.huber_delta = p.as_double();}
      else if (n == "sigma_r_incidence_exp") {icp_prm_.sigma_r_incidence_exp = p.as_double();}
      else if (n == "max_incidence_deg") {icp_prm_.max_incidence_deg = p.as_double();}
      else if (n == "grazing_soft_deg") {icp_prm_.grazing_soft_deg = p.as_double();}
      else if (n == "grazing_soft_gain") {icp_prm_.grazing_soft_gain = p.as_double();}
      else if (n == "icp_cov_model") {icp_prm_.cov_model = p.as_int();}
      else if (n == "edge_weight_L") {icp_prm_.edge_weight_L = p.as_double(); icp_prm_.collect_diagnostics = icp_prm_.edge_weight_L > 0;}
      else if (n == "edge_lambda_sil") {icp_prm_.edge_lambda_sil = p.as_double();}
      else if (n == "edge_lambda_cor") {icp_prm_.edge_lambda_cor = p.as_double();}
      else if (n == "edge_lambda_row") {icp_prm_.edge_lambda_row = p.as_double();}
      else if (n == "edge_L_row") {icp_prm_.edge_L_row = p.as_double();}
      else if (n == "edge_alpha0_deg") {icp_prm_.edge_alpha0_deg = p.as_double();}
      else if (n == "tilt_process_std_deg") {icp_prm_.tilt_process_std_deg = p.as_double();}
      else if (n == "silhouette_gate") {icp_prm_.silhouette_gate = p.as_double();}
      else if (n == "yaw_info_min") {icp_prm_.yaw_info_min = p.as_double();}
      else if (n == "icp_silhouette") {icp_prm_.silhouette_enable = p.as_bool();}
      else if (n == "icp_silhouette_always_on") {icp_prm_.silhouette_always_on = p.as_bool();}
      else if (n == "bracket_gate_mode") {icp_prm_.bracket_gate_mode = p.as_string();}
      else if (n == "bracket_hinge_penalty") {icp_prm_.bracket_hinge_penalty = p.as_bool();}
      else if (n == "extent_term") {icp_prm_.extent_enable = p.as_bool();}
      else if (n == "tilt_mode") {icp_prm_.tilt_mode = p.as_string(); tracks_.clear();}
      else if (n == "quadrant_mode") {icp_prm_.quadrant_mode = p.as_string();}
      else if (n == "support_tilt_enable") {icp_prm_.support_tilt_enable = p.as_bool();}
      else if (n == "support_tilt_std_deg") {icp_prm_.support_tilt_std_deg = p.as_double();}
      else if (n == "support_tilt_limit_deg") {icp_prm_.support_tilt_limit_deg = p.as_double();}
      else if (n == "ambiguity_margin") {icp_prm_.ambiguity_margin = p.as_double();}
      else if (n == "min_hits") {icp_prm_.min_hits = static_cast<int>(p.as_int());}
      else if (n == "max_iter") {icp_prm_.max_iter = static_cast<int>(p.as_int());}
      else if (n == "icp_threads") {icp_prm_.threads = std::clamp<int64_t>(p.as_int(), 1, 4);}
      else if (n == "icp_enable") {icp_enable_ = p.as_bool(); tracks_.clear();}
      else if (n == "kf_enable") {kf_enable_ = p.as_bool(); tracks_.clear();}
      else if (n == "model_stl") {
        try {
          auto mesh = loadBinaryStl(p.as_string()); auto faces = selectFitFaces(mesh);
          mesh_ = std::move(mesh); fit_faces_ = std::move(faces); model_stl_ = p.as_string();
          tracks_.clear();
        } catch (const std::exception & e) {
          rcl_interfaces::msg::SetParametersResult failure; failure.successful = false;
          failure.reason = e.what(); return failure;
        }
      }
      else if (n == "timing_log") {timing_log_ = p.as_bool();}
      else if (n == "quadrant_hold_frames") {quadrant_hold_frames_ = static_cast<int>(p.as_int());}
      else if (n == "debug_gate_log") {debug_gate_log_ = p.as_bool();}
    }
    warnEdgeOverridesGrazing();
    rcl_interfaces::msg::SetParametersResult result;
    kf_prm_ = kf_params;
    photo_prm_ = photo_params;
    result.successful = true;
    return result;
  }

  double computeDt(const std_msgs::msg::Header & header)
  {
    const double now = header.stamp.sec + header.stamp.nanosec * 1e-9;
    double dt = 0.1;
    if (last_stamp_ > 0.0 && now > last_stamp_) {dt = now - last_stamp_;}
    last_stamp_ = now;
    return dt;
  }

  void publishCloud(const Cloud & cloud, const std_msgs::msg::Header & header,
    const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr & pub)
  {
    if (pub->get_subscription_count() == 0) {return;}
    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(cloud, msg);
    if (output_.active()) {
      for (sensor_msgs::PointCloud2Iterator<float> x(msg, "x"); x != x.end(); ++x) {
        geometry_msgs::msg::Point p; p.x = x[0]; p.y = x[1]; p.z = x[2];
        output_.point(p); x[0] = p.x; x[1] = p.y; x[2] = p.z;
      }
    }
    msg.header = header;
    pub->publish(msg);
  }

  // Appends the five shape/label markers of the current slot to marker_acc_ (published once per frame).
  void publishMarkers(const StepBlockResult & r, const std_msgs::msg::Header & header)
  {
    using Marker = visualization_msgs::msg::Marker;
    auto & arr = marker_acc_;
    for (int id = 0; id < 5; ++id) {
      Marker m;
      // shapes (cylinder, blocks, heading arrow) in "step_block"; the text label in its own
      // namespace so rviz can hide the shapes and keep the label next to the CAD mesh.
      m.header = header; m.ns = id == 4 ? "step_block_label" : "step_block"; m.id = cur_slot_ * 10 + id;
      m.action = r.valid ? Marker::ADD : Marker::DELETE;
      m.pose.orientation.w = 1.0;
      if (!r.valid) {arr.markers.push_back(m); continue;}
      m.pose.position.x = r.cl.x(); m.pose.position.y = r.cl.y();
      m.pose.orientation.z = std::sin(r.yaw_h / 2.0);
      m.pose.orientation.w = std::cos(r.yaw_h / 2.0);
      m.color.a = 0.35f;
      if (id == 0) {
        m.type = Marker::CYLINDER;
        m.pose.position.z = r.zbase - 0.025;
        m.scale.x = 0.165; m.scale.y = 0.165; m.scale.z = 0.05;
        m.color.r = 1.0f; m.color.g = 0.85f;
      } else if (id == 1) {
        m.type = Marker::CUBE;
        m.pose.position.z = r.zbase + prm_.low_h / 2.0;
        m.scale.x = prm_.low_side; m.scale.y = prm_.low_side; m.scale.z = prm_.low_h;
        m.color.r = 0.1f; m.color.g = 0.5f; m.color.b = 1.0f;
      } else if (id == 2) {
        m.type = Marker::CUBE;
        m.pose.position.x = r.cu.x(); m.pose.position.y = r.cu.y();
        m.pose.position.z = r.zbase + prm_.low_h + prm_.up_h / 2.0;
        m.scale.x = prm_.up_side; m.scale.y = prm_.up_side; m.scale.z = prm_.up_h;
        m.color.r = 1.0f; m.color.g = 0.2f; m.color.b = 0.2f;
      } else if (id == 3) {
        m.type = Marker::ARROW;
        m.pose.position.x = 0.0; m.pose.position.y = 0.0;
        m.pose.orientation.z = 0.0; m.pose.orientation.w = 1.0;
        m.scale.x = 0.008; m.scale.y = 0.02; m.scale.z = 0.02;
        m.color.g = 1.0f; m.color.a = 1.0f;
        geometry_msgs::msg::Point start, end;
        start.x = r.cl.x(); start.y = r.cl.y(); start.z = r.zbase + prm_.low_h;
        end.x = start.x + 4.0 * (r.cu.x() - r.cl.x());
        end.y = start.y + 4.0 * (r.cu.y() - r.cl.y()); end.z = start.z;
        m.points = {start, end};
      } else {
        m.type = Marker::TEXT_VIEW_FACING;
        // Compact three-line label just above the target (2.5 cm letters). No spaces on
        // purpose: rviz2 Humble renders a TEXT_VIEW_FACING space ~10x too wide (~0.4 m at
        // 4 cm letters), which scattered the old one-line label across several metres.
        m.pose.position.z = r.zbase + prm_.low_h + prm_.up_h + 0.06;
        m.scale.z = 0.025;
        m.color.r = m.color.g = m.color.b = m.color.a = 1.0f;
        char label[192];
        std::snprintf(label, sizeof(label),
          "A%d,yaw=%.0fdeg,rms=%.0fmm\nmargin=%.0fdeg,|d|=%.0fmm\ntape=%zu,low=%zu,up=%zu",
          cur_slot_ + 1, r.yaw_h * 180.0 / M_PI, r.rms * 1000.0, r.margin_deg, r.offset * 1000.0,
          r.tape_count, r.lower_count, r.upper_count);
        m.text = label;
      }
      output_.pose(m.pose);
      arr.markers.push_back(m);
    }
  }

  // Publishes on the current slot's topic and, for the primary target, on the un-numbered one.
  // Targets that are not confirmed yet publish nothing.
  template<class Pub, class Msg>
  void publishSlot(const Pub & primary, const std::vector<Pub> & slots, const Msg & msg)
  {
    if (!cur_publish_) {return;}
    slots[cur_slot_]->publish(msg);
    if (cur_primary_) {primary->publish(msg);}
  }

  void resetTracking()
  {
    tracks_.clear(); tilt_ = {}; have_icp_yaw_ = false; last_stamp_ = 0.0; kf_.reset(); yaw_window_.clear(); quad_anchor_.clear(); anchor_gap_ = 0; parked_anchors_.clear();
  }

  struct EgoPose {double stamp = 0, x = 0, y = 0, yaw = 0;};

  // Pose of the published frame at `stamp` from the odometry received so far: interpolated, or
  // carried up to 0.15 s past the newest sample at the rate of the last two.
  bool egoPoseAt(double stamp, EgoPose & out) const
  {
    const auto n = ego_poses_.size();
    if (n < 2 || stamp < ego_poses_.front().stamp || stamp > ego_poses_.back().stamp + 0.15) {return false;}
    std::size_t i = 1;
    while (i + 1 < n && ego_poses_[i].stamp < stamp) {++i;}
    const auto & a = ego_poses_[i - 1]; const auto & b = ego_poses_[i];
    if (b.stamp - a.stamp > 0.35) {return false;}
    const double u = (stamp - a.stamp) / (b.stamp - a.stamp);
    out.stamp = stamp; out.x = a.x + u * (b.x - a.x); out.y = a.y + u * (b.y - a.y);
    out.yaw = a.yaw + u * std::remainder(b.yaw - a.yaw, 2 * M_PI);
    return true;
  }

  // Motion of the detector's own (leveled lidar) frame since the previous scan, for the KF.
  void updateEgoMotion(double stamp)
  {
    have_ego_ = false;
    if (!ego_sub_) {return;}
    EgoPose now;
    const bool ok = egoPoseAt(stamp, now);
    if (ok && have_ego_pose_ && stamp > ego_pose_.stamp && stamp - ego_pose_.stamp < 0.5) {
      const double wx = now.x - ego_pose_.x, wy = now.y - ego_pose_.y;
      // world -> axes of the published frame at the previous scan -> detector axes (output_yaw_)
      const double a = -(ego_pose_.yaw + output_yaw_), c = std::cos(a), s = std::sin(a);
      ego_ << c * wx - s * wy, s * wx + c * wy, std::remainder(now.yaw - ego_pose_.yaw, 2 * M_PI);
      // An odometry restart or jump is not motion of the robot.
      have_ego_ = ego_.head<2>().norm() < 0.5 && std::abs(ego_[2]) < 0.8;
    }
    have_ego_pose_ = ok; if (ok) {ego_pose_ = now;}
    if (have_ego_ != ego_seen_) {
      ego_seen_ = have_ego_;
      RCLCPP_INFO(get_logger(), have_ego_ ? "odometry in use: the KF predicts with the robot's own motion (%s)" :
        "odometry not usable (%s): the KF falls back to the gyro", ego_odom_topic_.c_str());
    }
  }

  // SharedPtr, not UniquePtr: rclcpp copies the whole 12.6 MB scan to hand out a UniquePtr. The scan is allocated
  // for this one callback, so it may be changed.
  void onCloud(sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    updateEgoMotion(msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9);
    auto level = level_filter_.at(imuStamp(msg->header.stamp) + imu_level_time_offset_);
    level.valid = level.valid && imu_level_enable_;
    if (level.valid != last_level_valid_) {resetTracking();}
    last_level_valid_ = level.valid;
    output_ = StepBlockOutput(level, output_frame_ == "raw", output_yaw_);
    const double previous_level_stamp = last_stamp_ + imu_level_time_offset_;
    const double dt = computeDt(msg->header);
    const double imu_yaw_rate = level_filter_.targetYawRate(previous_level_stamp, last_stamp_ + imu_level_time_offset_);
    // Same interval (scan midpoint to scan midpoint) from the target's IMU. Used only together with
    // the leveled frame: without it the lidar's own turning is unknown and the yaw axes differ.
    for (std::size_t s = 0; s < agent_imu_subs_.size(); ++s) {
      agent_rates_[s] = level.valid ? agent_yaws_[s].rate(previous_level_stamp, last_stamp_ + imu_level_time_offset_) :
        std::numeric_limits<double>::quiet_NaN();
      if (std::isfinite(agent_rates_[s]) != agent_rate_seen_[s]) {
        agent_rate_seen_[s] = std::isfinite(agent_rates_[s]);
        RCLCPP_INFO(get_logger(), agent_rate_seen_[s] ? "agent %zu IMU in use: its yaw rate drives the KF prediction" :
          "agent %zu IMU not usable (no data, gap, or leveling off): KF runs without it", s + 1);
      }
    }
    agent_yaw_rate_ = std::numeric_limits<double>::quiet_NaN();   // set for each track in turn below
    for (auto it = parked_anchors_.begin(); it != parked_anchors_.end();) {
      it->second.age += dt;
      if (level.valid && std::isfinite(imu_yaw_rate)) {
        const double own = agent_rates_[it->first];
        it->second.anchor.advance(dt * (imu_yaw_rate + (std::isfinite(own) ? own : 0.0)));
      }
      if (it->second.age > 60) {it = parked_anchors_.erase(it);} else {++it;}
    }
    const sensor_msgs::msg::PointCloud2 * input = msg.get();
    if (!level.valid && imu_level_enable_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "IMU unavailable at cloud stamp: raw-cloud fallback");
    }
    if (!output_frame_id_.empty()) {      // every result of this scan carries input->header
      msg->header.frame_id = output_frame_id_;
    }
    geometry_msgs::msg::Vector3Stamped level_msg;
    level_msg.header = input->header;
    // Tilt about the published frame's x and y axes (small angles turn like a vector).
    const double level_c = std::cos(output_yaw_), level_s = std::sin(output_yaw_);
    level_msg.vector.x = level.valid ? (level_c * level.roll - level_s * level.pitch) * 180 / M_PI : 0;
    level_msg.vector.y = level.valid ? (level_s * level.roll + level_c * level.pitch) * 180 / M_PI : 0;
    level_msg.vector.z = level.valid ? 1 : 0;
    level_pub_->publish(level_msg);
    const auto cloud = organizedScan(*msg, level, photo_prm_.enable);
    if (cloud.valid.empty()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "invalid cloud: point_type:=original with FLOAT32 xyz and UINT16 reflectivity required");
    }
    // ---- every tape candidate, evaluated against the track it lies nearest to ----
    std::vector<StepBlockTrackRef> refs;
    for (auto & t : tracks_) {
      if (t.have_prior && t.prior_age < std::numeric_limits<int>::max()) {++t.prior_age;}
      StepBlockTrackRef ref;
      ref.xy = t.xy;
      ref.prior = t.have_prior && t.prior_age <= prm_.prior_max_age ? &t.prior : nullptr;
      ref.lock = &t.zbase_lock;
      refs.push_back(ref);
    }
    StepBlockResult summary;
    const auto candidates = detectStepBlocks(cloud, prm_, refs, &summary);

    // Each track takes the best valid candidate matched to it (lowest fit rms); when it has none
    // this frame it keeps the best rejected one for the diagnostics and coasts on its KF.
    std::vector<const StepBlockResult *> assigned(tracks_.size(), nullptr);
    for (const auto & c : candidates) {
      if (c.track_index < 0) {continue;}
      const auto *& cur = assigned[c.track_index];
      if (!cur || (c.valid && !cur->valid) || (c.valid == cur->valid &&
        (c.valid ? c.rms < cur->rms : c.above_count > cur->above_count)))
      {cur = &c;}
    }
    // Two tracks that ended up on the same block: the newer one goes.
    std::vector<bool> drop(tracks_.size(), false);
    for (std::size_t a = 0; a < tracks_.size(); ++a) {
      for (std::size_t b = a + 1; b < tracks_.size(); ++b) {
        if (drop[a] || drop[b] || !assigned[a] || !assigned[b] || !assigned[a]->valid || !assigned[b]->valid) {continue;}
        if ((assigned[a]->cl - assigned[b]->cl).norm() < track_min_separation_) {
          drop[tracks_[a].born <= tracks_[b].born ? b : a] = true;
        }
      }
    }
    // Valid candidates that belong to no track start new ones, best fit first, while slots are free.
    std::vector<const StepBlockResult *> fresh;
    for (const auto & c : candidates) {if (c.valid && c.track_index < 0) {fresh.push_back(&c);}}
    std::sort(fresh.begin(), fresh.end(), [](const StepBlockResult * a, const StepBlockResult * b) {return a->rms < b->rms;});
    std::vector<const StepBlockResult *> started;
    for (const auto * c : fresh) {
      bool duplicate = false;      // the same block seen through a second tape cluster
      for (const auto * other : started) {duplicate = duplicate || (c->cl - other->cl).norm() < track_min_separation_;}
      for (std::size_t t = 0; t < tracks_.size(); ++t) {
        duplicate = duplicate || (!drop[t] && (c->cl - tracks_[t].xy).norm() < track_min_separation_);
      }
      int slot = -1;
      for (int candidate_slot = 0; candidate_slot < max_targets_ && slot < 0; ++candidate_slot) {
        bool used = false;
        for (std::size_t t = 0; t < tracks_.size(); ++t) {used = used || (!drop[t] && tracks_[t].slot == candidate_slot);}
        if (!used) {slot = candidate_slot;}
      }
      if (duplicate || slot < 0) {continue;}
      Track t; t.slot = slot; t.born = ++track_counter_; t.xy = c->cl;
      // A target re-acquired where it was lost keeps the facing the gyros carried meanwhile.
      const auto parked = parked_anchors_.find(slot);
      if (parked != parked_anchors_.end()) {
        if ((c->cl - parked->second.xy).norm() < 0.5) {t.quad_anchor = parked->second.anchor;}
        parked_anchors_.erase(parked);
      }
      tracks_.push_back(std::move(t)); assigned.push_back(c); drop.push_back(false); started.push_back(c);
    }

    // ---- which agent each track is, by the strips on its band (StepBlockResult::agent_id) ----
    // Five frames one way make a track sure. A track followed without a break stays the block it was,
    // so once its count is full a reading the other way is a misreading and is left out. Only tracks
    // close enough to have changed places are read both ways again, and so are two tracks sure of being
    // the same agent (one of them was read wrongly). A track that comes away from either has to be
    // read afresh before its count is full.
    constexpr int kIdSure = 5, kIdMax = 10;
    for (std::size_t i = 0; i < tracks_.size(); ++i) {
      if (drop[i]) {continue;}
      auto & t = tracks_[i];
      bool contested = false;
      for (std::size_t j = 0; j < tracks_.size(); ++j) {
        const auto & o = tracks_[j];
        if (j == i || drop[j] || o.hits < track_confirm_frames_) {continue;}   // a track yet to last is no neighbour
        contested = contested || (t.xy - o.xy).norm() < track_id_recheck_range_ ||
          (std::abs(t.id_votes) >= kIdSure && std::abs(o.id_votes) >= kIdSure && (t.id_votes > 0) == (o.id_votes > 0));
      }
      if (t.id_contested && !contested) {t.id_votes = std::clamp(t.id_votes, -kIdSure, kIdSure);}
      t.id_contested = contested;
      if (!assigned[i] || !assigned[i]->valid || !assigned[i]->agent_id) {continue;}
      const int vote = assigned[i]->agent_id == 1 ? 1 : -1;
      if (!contested && std::abs(t.id_votes) == kIdMax && vote * t.id_votes < 0) {continue;}
      t.id_votes = std::clamp(t.id_votes + vote, -kIdMax, kIdMax);
    }
    // Two agents carry bands. So when one track is sure of its band and just one other lasting track is not
    // (too far to read, or not read yet), that one is taken as the other agent. Its own band still counts:
    // once it is sure itself, it is named by that.
    Track * sure = nullptr, * left = nullptr;
    int n_sure = 0, n_left = 0, left_was = -1;
    for (std::size_t i = 0; i < tracks_.size(); ++i) {
      if (drop[i]) {continue;}
      auto & t = tracks_[i];
      const int was = t.agent;
      t.agent = std::abs(t.id_votes) >= kIdSure ? (t.id_votes > 0 ? 0 : 1) : -1;
      if (t.agent >= 0) {sure = &t; ++n_sure;} else if (t.hits >= track_confirm_frames_) {left = &t; left_was = was; ++n_left;}
    }
    // Not begun while the sure track is coasting: a track that starts then may be the same block found again.
    if (n_sure == 1 && n_left == 1 && (sure->misses == 0 || left_was == 1 - sure->agent)) {
      left->agent = 1 - sure->agent;
      if (left_was != left->agent) {
        RCLCPP_INFO(get_logger(), "agent %d taken as the one left: the other track is sure of its tape", left->agent + 1);
      }
    }
    for (std::size_t i = 0; i < tracks_.size(); ++i) {
      auto & t = tracks_[i];
      const int wanted = t.agent;
      if (drop[i] || wanted < 0 || t.slot == wanted || wanted >= max_targets_) {continue;}
      Track * holder = nullptr;
      for (std::size_t j = 0; j < tracks_.size(); ++j) {if (!drop[j] && tracks_[j].slot == wanted) {holder = &tracks_[j];}}
      // Two tracks sure of being the same agent: the one already there stays.
      if (holder && std::abs(holder->id_votes) >= kIdSure && (holder->id_votes > 0 ? 0 : 1) == wanted) {continue;}
      if (t.confirmed || (holder && holder->confirmed)) {
        RCLCPP_INFO(get_logger(), holder ? "agent %d and agent %d swapped by their tape" : "agent %d renumbered to agent %d by its tape",
          t.slot + 1, wanted + 1);
      }
      if (holder) {holder->slot = t.slot;}
      t.slot = wanted;
      if (!t.confirmed) {   // as when a track starts: the facing parked under the number it now has
        const auto parked = parked_anchors_.find(wanted);
        if (parked != parked_anchors_.end() && (t.xy - parked->second.xy).norm() < 0.5) {
          t.quad_anchor = parked->second.anchor; parked_anchors_.erase(parked);
        }
      }
    }

    // ---- per target: ICP, KF, outputs ----
    acc_tape_.clear(); acc_lower_.clear(); acc_upper_.clear(); acc_edges_.clear(); acc_hits_.clear();
    marker_acc_.markers.clear();
    int primary_slot = max_targets_;
    for (std::size_t t = 0; t < tracks_.size(); ++t) {
      if (!drop[t] && tracks_[t].confirmed) {primary_slot = std::min(primary_slot, tracks_[t].slot);}
    }
    std::vector<bool> slot_active(max_targets_, false);
    for (std::size_t i = 0; i < tracks_.size(); ++i) {
      if (drop[i]) {continue;}
      auto & t = tracks_[i];
      StepBlockResult r;
      if (assigned[i]) {r = *assigned[i];} else {r.verdict = "no candidate near the target";}
      r.timings = summary.timings; r.candidate_verdicts = summary.candidate_verdicts;
      r.evaluated_candidates = summary.evaluated_candidates;
      if (r.valid) {
        t.zbase_lock.observe(r, prm_);
        t.prior = r; t.prior_age = 0; t.have_prior = true;
        t.misses = 0;
        // A block whose band can be read is held back until it is read, so that it first appears under its own number.
        const bool id_pending = (r.agent_id || t.id_votes) && t.agent < 0 &&
          t.hits < track_confirm_frames_ + 2 * kIdSure;
        if (++t.hits >= track_confirm_frames_ && !t.confirmed && !id_pending) {
          t.confirmed = true;
          primary_slot = std::min(primary_slot, t.slot);
          geometry_msgs::msg::Point at; at.x = r.cl.x(); at.y = r.cl.y(); output_.point(at);
          RCLCPP_INFO(get_logger(), "agent %d acquired at x=%.2f y=%.2f", t.slot + 1, at.x, at.y);
        }
      } else {++t.misses;}
      cur_slot_ = t.slot; cur_id_votes_ = t.id_votes; cur_publish_ = t.confirmed; cur_primary_ = t.confirmed && t.slot == primary_slot;
      // The IMU of the agent this track is: by its band once that is sure or as the one left (Track::agent), by its number where bands
      // are not read. A track not yet told apart gets none (another robot's turning is worse than none).
      agent_yaw_rate_ = prm_.tape_pitch_split <= 0 ? agent_rates_[t.slot] :
        t.agent >= 0 ? agent_rates_[t.agent] : std::numeric_limits<double>::quiet_NaN();
      std::swap(tilt_, t.tilt); std::swap(have_icp_yaw_, t.have_icp_yaw); std::swap(icp_yaw_, t.icp_yaw); std::swap(kf_, t.kf);
      std::swap(quad_count_, t.quad_count); std::swap(yaw_window_, t.yaw_window);
      std::swap(quad_anchor_, t.quad_anchor); std::swap(anchor_gap_, t.anchor_gap);
      const auto filtered = processTarget(r, cloud, input, dt, level, level_msg, imu_yaw_rate);
      std::swap(tilt_, t.tilt); std::swap(have_icp_yaw_, t.have_icp_yaw); std::swap(icp_yaw_, t.icp_yaw); std::swap(kf_, t.kf);
      std::swap(quad_count_, t.quad_count); std::swap(yaw_window_, t.yaw_window);
      std::swap(quad_anchor_, t.quad_anchor); std::swap(anchor_gap_, t.anchor_gap);
      // The KF while it takes this scan's detection, the detection itself when it does not: a KF that
      // rejects its measurements coasts off, and a track that followed it lost the block to a second track.
      if (r.valid && !(filtered.valid && filtered.frames_since_update == 0)) {t.xy = r.cl;}
      else if (filtered.valid) {t.xy = filtered.t.head<2>();}
      // A target that was never confirmed is given up at once; a confirmed one after track_drop_frames.
      drop[i] = t.misses >= (t.confirmed ? track_drop_frames_ : 2);
      if (drop[i] && t.confirmed) {RCLCPP_INFO(get_logger(), "agent %d lost", t.slot + 1);}
      if (drop[i] && t.confirmed && t.quad_anchor.active()) {parked_anchors_[t.slot] = {t.quad_anchor, t.xy, 0.0};}
      slot_active[t.slot] = !drop[i];
    }
    for (std::size_t i = tracks_.size(); i-- > 0;) {if (drop[i]) {tracks_.erase(tracks_.begin() + i);}}
    if (tracks_.empty()) {
      // Nothing tracked: show what the detector looked at, as the single-target node did.
      acc_tape_ = summary.tape; acc_lower_ = summary.lower; acc_upper_ = summary.upper; acc_edges_ = summary.edges;
      if (debug_gate_log_) {
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "no target: evaluated=%d %s | %s",
          summary.evaluated_candidates, summary.verdict.c_str(), summary.candidate_verdicts.c_str());
      }
    }
    // Remove the shapes of slots that hold no target (deleting a marker that is not there is harmless).
    for (int slot = 0; slot < max_targets_; ++slot) {
      if (slot_active[slot]) {continue;}
      cur_slot_ = slot;
      publishMarkers(StepBlockResult{}, input->header);
      visualization_msgs::msg::Marker m;
      m.header = input->header; m.ns = "step_block_model"; m.id = slot;
      m.action = visualization_msgs::msg::Marker::DELETE; m.pose.orientation.w = 1.0;
      marker_acc_.markers.push_back(m);
    }
    publishCloud(acc_hits_, input->header, icp_hits_pub_);
    publishCloud(acc_tape_, input->header, tape_pub_);
    publishCloud(acc_lower_, input->header, lower_pub_);
    publishCloud(acc_upper_, input->header, upper_pub_);
    publishCloud(acc_edges_, input->header, edges_pub_);
    markers_pub_->publish(marker_acc_);
  }

  // Detector result of one target -> ICP -> KF -> its outputs. Uses tilt_, icp_yaw_ and kf_ as the
  // state of the target being processed (onCloud swaps each track's state in and out).
  template<class CloudT, class LevelT>
  StepBlockKfResult processTarget(const StepBlockResult & r, const CloudT & cloud,
    const sensor_msgs::msg::PointCloud2 * input, double dt, const LevelT & level,
    const geometry_msgs::msg::Vector3Stamped & level_msg, double imu_yaw_rate)
  {
    StepBlockIcpResult icp;
    // Carry the facing reference by the turn both gyros report. A short IMU dropout (wifi) keeps
    // the reference; a long one drops it.
    if (agent_quadrant_anchor_ && level.valid && std::isfinite(imu_yaw_rate) && std::isfinite(agent_yaw_rate_)) {
      quad_anchor_.advance(dt * (imu_yaw_rate + agent_yaw_rate_)); anchor_gap_ = 0;
    } else if (++anchor_gap_ > 10) {
      quad_anchor_.clear();
    } else if (level.valid && std::isfinite(imu_yaw_rate)) {
      quad_anchor_.advance(dt * imu_yaw_rate);   // short agent IMU dropout: lidar gyro only
    }
    const bool anchor_on = agent_quadrant_anchor_ && anchor_gap_ <= 10;
    if (r.valid) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header = input->header;
      pose.pose.position.x = r.base_center.x();
      pose.pose.position.y = r.base_center.y();
      pose.pose.position.z = r.base_center.z();
      pose.pose.orientation.z = std::sin(r.yaw_h / 2.0);
      pose.pose.orientation.w = std::cos(r.yaw_h / 2.0);
      output_.pose(pose.pose);
      publishSlot(pose_pub_, slot_pose_pubs_, pose);
      if (icp_enable_) {
        icp_prm_.bands = prm_;
        icp = icpStepBlock(cloud, r, mesh_, fit_faces_, icp_prm_, tilt_, have_icp_yaw_ ? &icp_yaw_ : nullptr);
        if (icp.threads_missing) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "ICP: could not start all %d threads, running with fewer",
            icp_prm_.threads);
        }
        if (icp.quadrant_conflict) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
            "ICP quadrant conflict: detector k=0 but lowest-cost k=%d (margin=%.3f)", icp.cost_best_k, icp.cost_margin);
        }
        if (icp.valid) {
          // The block looks the same every quarter turn, and the facing picked this frame can flip
          // when the fit is poor. A facing other than the one reported so far is taken only after
          // it has won quadrant_hold_frames frames in a row; until then the yaw is reported in the
          // facing held so far (the position hardly differs between facings).
          if (anchor_on) {
            int turns = 0; bool rebased = false;
            if (r.label_from_gap) {rebased = quad_anchor_.set(icp.yaw);} else {
              icp.yaw = quad_anchor_.apply(icp.yaw, &turns, &rebased);
            }
            if (rebased) {
              RCLCPP_INFO(get_logger(), "agent %d facing set from the lidar (start of track, or it outvoted the gyro-carried facing)", cur_slot_ + 1);
              kf_.reset();
            }
          } else if (quadrant_hold_frames_ > 0 && have_icp_yaw_) {
            const int turns = static_cast<int>(std::round(std::remainder(icp.yaw - icp_yaw_, 2 * M_PI) / M_PI_2));
            if (turns == 0) {
              quad_count_ = 0;
            } else if (++quad_count_ < quadrant_hold_frames_) {
              icp.yaw = std::remainder(icp.yaw - turns * M_PI_2, 2 * M_PI);
            } else {
              quad_count_ = 0;
              RCLCPP_INFO(get_logger(), "agent %d facing changed by %d deg", cur_slot_ + 1, turns * 90);
            }
          }
          icp_yaw_ = icp.yaw; have_icp_yaw_ = true;
          geometry_msgs::msg::PoseWithCovarianceStamped refined;
          refined.header = input->header;
          refined.pose.pose.position.x = icp.t.x(); refined.pose.pose.position.y = icp.t.y();
          refined.pose.pose.position.z = icp.t.z();
          step_icp::Vec5 theta; theta << icp.t.x(), icp.t.y(), icp.roll, icp.pitch, icp.yaw;
          const Eigen::Quaterniond q(step_icp::Pose(theta, icp.t.z()).R);
          refined.pose.pose.orientation.x = q.x(); refined.pose.pose.orientation.y = q.y();
          refined.pose.pose.orientation.z = q.z(); refined.pose.pose.orientation.w = q.w();
          const std::array<int, 5> axes{0, 1, 3, 4, 5};
          for (int a = 0; a < 5; ++a) {for (int b = 0; b < 5; ++b) {
            refined.pose.covariance[axes[a] * 6 + axes[b]] = icp.cov(a, b);
          }}
          refined.pose.covariance[14] = std::max(1e-6, r.zbase_span * r.zbase_span / 12);
          output_.pose(refined.pose.pose);
          output_.covariance(refined.pose.covariance);
          publishSlot(icp_pose_pub_, slot_icp_pubs_, refined);
        }
      }
    }
    PhotoResult photo;
    photo.reason = photo_prm_.enable ? "icp_invalid" : "disabled";
    double photo_us = 0;
    if (kf_enable_ && icp.valid && photo_prm_.enable) {
      const auto start = std::chrono::steady_clock::now();
      photo = estimatePhotoYaw(*input, icp.t.x(), icp.t.y(), r.zbase, r.yaw_h + icp.k * M_PI_2, photo_prm_);
      photo_us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - start).count();
    }
    auto kf_params = kf_prm_;
    // With the robot's own motion known from odometry the state is the target's motion over ground,
    // so only the target's own acceleration has to be allowed for.
    if (have_ego_ && kf_ego_accel_std_ > 0) {kf_params.accel_std = std::max(kf_ego_accel_std_, kf_params.accel_std_min);}
    else if (level.valid) {kf_params.accel_std = std::max(kf_params.accel_std, imu_level_kf_accel_std_);}
    // Both gyros known: the turn since the last scan is known, so this frame's ICP yaw can be
    // compared with the recent ones. One that disagrees with their median keeps its position but
    // its yaw gets a variance the KF ignores.
    if (agent_yaw_outlier_deg_ > 0 && level.valid && std::isfinite(imu_yaw_rate) && std::isfinite(agent_yaw_rate_)) {
      yaw_window_.advance(dt * (imu_yaw_rate + agent_yaw_rate_));
      if (icp.valid) {
        const auto verdict = yaw_window_.check(icp.yaw, agent_yaw_outlier_deg_ * M_PI / 180, agent_yaw_rebase_frames_);
        if (verdict == YawOutlierWindow::kRebase) {
          RCLCPP_INFO(get_logger(), "agent %d: heading re-based on the lidar at %.1f deg (it disagreed with the gyro-carried heading for %d frames)",
            cur_slot_ + 1, icp.yaw * 180 / M_PI, agent_yaw_rebase_frames_);
          kf_.reset();
        } else if (verdict == YawOutlierWindow::kIgnore) {
          ++yaw_outliers_;
          RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
            "agent %d: ICP yaw %.1f deg disagrees with the gyro-carried heading, not used (%llu so far)",
            cur_slot_ + 1, icp.yaw * 180 / M_PI, static_cast<unsigned long long>(yaw_outliers_));
          icp.cov.row(4).setZero(); icp.cov.col(4).setZero();
          icp.cov(4, 4) = std::pow(30 * M_PI / 180, 2);
          // The next ICP starts from, and the facing hold compares with, the heading the gyros
          // support - not the one just refused.
          if (yaw_window_.haveReference()) {icp_yaw_ = std::remainder(yaw_window_.reference(), 2 * M_PI);}
        }
      }
    } else {
      yaw_window_.clear();
    }
    StepBlockKfResult filtered;
    if (kf_enable_ && icp_enable_) {
      // Seen square-on the fit pivots about the visible points, so yaw noise drags the centre
      // sideways (rear view 2026-12-03: 1.03 mm per degree, half of the sideways variance). Turn
      // the centre back about those points by the yaw departure from the gyro-carried reference.
      auto kf_in = icp;
      if (kf_xy_yaw_pivot_ && icp.valid && anchor_on && quad_anchor_.active() && !r.lower.empty()) {
        Eigen::Vector2d mid = Eigen::Vector2d::Zero();
        for (const auto & q : r.lower) {mid += Eigen::Vector2d(q.x, q.y);}
        mid /= static_cast<double>(r.lower.size());
        const Eigen::Vector2d arm(icp.t.x() - mid.x(), icp.t.y() - mid.y());
        const Eigen::Vector2d c = mid +
          Eigen::Rotation2Dd(-std::remainder(icp.yaw - quad_anchor_.reference(), 2 * M_PI)) * arm;
        kf_in.t.x() = c.x(); kf_in.t.y() = c.y();
      }
      if (photo.valid && !icp.ambiguous) {
        auto observation = kf_in;
        observation.yaw = photo.yaw_rad;
        observation.cov.row(4).setZero(); observation.cov.col(4).setZero();
        observation.cov(4, 4) = std::pow(photo_prm_.yaw_sigma_deg * M_PI / 180, 2);
        filtered = kf_.step(observation, dt, std::max(1e-6, r.zbase_span * r.zbase_span / 12), kf_params, level.valid ? imu_yaw_rate : std::numeric_limits<double>::quiet_NaN(), agent_yaw_rate_, have_ego_ ? &ego_ : nullptr);
      } else {
        filtered = kf_.step(kf_in, dt, std::max(1e-6, r.zbase_span * r.zbase_span / 12), kf_params, level.valid ? imu_yaw_rate : std::numeric_limits<double>::quiet_NaN(), agent_yaw_rate_, have_ego_ ? &ego_ : nullptr);
      }
      if (filtered.valid && std::isfinite(agent_yaw_rate_)) {yaw_window_.setReference(filtered.yaw);}
      if (filtered.valid) {
        geometry_msgs::msg::PoseWithCovarianceStamped pose;
        geometry_msgs::msg::TwistWithCovarianceStamped twist;
        pose.header = twist.header = input->header;
        pose.pose.pose.position.x = filtered.t.x(); pose.pose.pose.position.y = filtered.t.y();
        pose.pose.pose.position.z = filtered.t.z();
        const Eigen::Quaterniond q(Eigen::AngleAxisd(filtered.yaw, Eigen::Vector3d::UnitZ()) *
          Eigen::AngleAxisd(filtered.pitch, Eigen::Vector3d::UnitY()) *
          Eigen::AngleAxisd(filtered.roll, Eigen::Vector3d::UnitX()));
        pose.pose.pose.orientation.x = q.x(); pose.pose.pose.orientation.y = q.y();
        pose.pose.pose.orientation.z = q.z(); pose.pose.pose.orientation.w = q.w();
        twist.twist.twist.linear.x = filtered.vx; twist.twist.twist.linear.y = filtered.vy;
        twist.twist.twist.angular.z = filtered.omega;
        for (int a = 0; a < 6; ++a) {for (int b = 0; b < 6; ++b) {
          pose.pose.covariance[a * 6 + b] = filtered.pose_cov(a, b);
          twist.twist.covariance[a * 6 + b] = filtered.twist_cov(a, b);
        }}
        output_.pose(pose.pose.pose); output_.covariance(pose.pose.covariance);
        output_.point(twist.twist.twist.linear); output_.point(twist.twist.twist.angular);
        output_.covariance(twist.twist.covariance);
        publishSlot(kf_pose_pub_, slot_kf_pose_pubs_, pose); publishSlot(kf_twist_pub_, slot_kf_twist_pubs_, twist);
      }
    }
    Cloud hits;
    std::unordered_map<int, float> sigma_scale;  // intensity = edge-weight sigma scale s (1 = unweighted) when diagnostics are on
    for (const auto & d : icp.face_diagnostics) {if (d.hit) {sigma_scale[d.index] = static_cast<float>(d.s);}}
    for (int i : icp.hit_idx) {
      pcl::PointXYZI q; q.x = cloud.x[i]; q.y = cloud.y[i]; q.z = cloud.z[i];
      const auto it = sigma_scale.find(i); q.intensity = it == sigma_scale.end() ? 0.f : it->second; hits.push_back(q);
    }
    // Diagnostic points of all targets go out together, once per frame.
    acc_hits_ += hits; acc_tape_ += r.tape; acc_lower_ += r.lower; acc_upper_ += r.upper; acc_edges_ += r.edges;
    publishMarkers(r, input->header);
    {
      // The CAD model (one rigid body: cylinder base + lower block + upper block) drawn at the ICP
      // pose, so the estimate can be compared with the raw points as a single shape.
      using Marker = visualization_msgs::msg::Marker;
      Marker m;
      m.header = input->header; m.ns = "step_block_model"; m.id = cur_slot_;
      m.action = icp.valid ? Marker::ADD : Marker::DELETE;
      if (icp.valid) {
        m.type = Marker::MESH_RESOURCE; m.mesh_resource = "file://" + model_stl_;
        m.scale.x = m.scale.y = m.scale.z = 0.001;  // STL is in millimetres
        m.pose.position.x = icp.t.x(); m.pose.position.y = icp.t.y(); m.pose.position.z = icp.t.z();
        step_icp::Vec5 theta; theta << icp.t.x(), icp.t.y(), icp.roll, icp.pitch, icp.yaw;
        const Eigen::Quaterniond q(step_icp::Pose(theta, icp.t.z()).R);
        m.pose.orientation.x = q.x(); m.pose.orientation.y = q.y();
        m.pose.orientation.z = q.z(); m.pose.orientation.w = q.w();
        m.color.r = 0.0f; m.color.g = 1.0f; m.color.b = 0.4f; m.color.a = 0.45f;
      } else {m.pose.orientation.w = 1.0;}
      output_.pose(m.pose);
      marker_acc_.markers.push_back(m);
    }
    if (debug_gate_log_) {
      char verdict[512];
      std::snprintf(verdict, sizeof(verdict),
        "valid=%d gate=%s candidate=%d evaluated=%d tape=%zu above=%zu lower=%zu upper=%zu "
        "edges=%zu rms=%.2fmm margin=%.1f prior_label=%d warm=%d dt=%.3f",
        r.valid, r.verdict.c_str(), r.candidate_index, r.evaluated_candidates,
        r.tape_count, r.above_count, r.lower_count, r.upper_count, r.edge_count,
        r.rms * 1000.0, r.margin_deg, r.label_from_prior, r.warm_started, dt);
      RCLCPP_INFO(get_logger(), "%s | %s", verdict, r.candidate_verdicts.c_str());
    }
    char timing[192] = "";
    if (timing_log_) {
      std::snprintf(timing, sizeof(timing),
        " | us crop=%.0f edge=%.0f seed=%.0f roi=%.0f fit=%.0f total=%.0f photo=%.0f",
        r.timings.crop_us, r.timings.edge_us, r.timings.seed_us,
        r.timings.roi_us, r.timings.fit_us, r.timings.total_us, photo_us);
    }
    char icp_log[256] = "";
    if (icp_enable_ && r.valid) {
      std::snprintf(icp_log, sizeof(icp_log),
        " | icp k=%d hits=%d/%d edge=%d rejected=%d/%d rms=%.2fmm yaw=%.2f roll=%.2f pitch=%.2f margin=%.3f rank=%d us=%.0f %s",
        icp.k, icp.n_hit, icp.n_hit + icp.n_miss, icp.n_edge, icp.n_rejected_flagged, icp.n_flagged, icp.rms_range_mm,
        icp.yaw * 180 / M_PI, icp.roll * 180 / M_PI, icp.pitch * 180 / M_PI,
        icp.cost_margin, icp.rank, icp.us, icp.verdict.c_str());
    }
    char kf_log[224] = "";
    if (kf_enable_) {
      std::snprintf(kf_log, sizeof(kf_log),
        " | kf x=%.4f y=%.4f yaw=%.2fdeg v=%.3fm/s w=%.2fdeg/s agent_w=%.2fdeg/s rej=%llu valid=%d age=%d",
        filtered.t.x(), filtered.t.y(), filtered.yaw * 180 / M_PI,
        std::hypot(filtered.vx, filtered.vy), filtered.omega * 180 / M_PI, agent_yaw_rate_ * 180 / M_PI,
        static_cast<unsigned long long>(filtered.rejects), filtered.valid, filtered.frames_since_update);
    }
    char photo_log[160];
    std::snprintf(photo_log, sizeof(photo_log), " | photo=%s rows=%d yaw=%.2f source=%s",
      photo.reason.c_str(), photo.n_rows, photo.yaw_rad * 180 / M_PI, !kf_enable_ ? "disabled" : (!icp.valid || !filtered.valid || filtered.rejected ? "none" :
      (photo.valid && !icp.ambiguous ? "photo" : "icp")));
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
      "agent=%d valid=%d range=%.2fm tape=%zu above=%zu lower=%zu upper=%zu edges=%zu "
      "rms=%.2fmm zbase_span=%.2fmm zbase_pinned=%d zbase_coarse=%d margin=%.1f heading=%.1f level=%.3f,%.3f level_valid=%d out=%s id=%d pitch=%.0fmm votes=%+d%s%s%s%s",
      cur_slot_, r.valid, r.cl.norm(), r.tape_count, r.above_count, r.lower_count, r.upper_count,
      r.edge_count, r.rms * 1000.0, r.zbase_span * 1000.0, r.zbase_pinned, r.zbase_coarse, r.margin_deg,
      r.yaw_h * 180.0 / M_PI, level_msg.vector.x, level_msg.vector.y, level.valid, output_frame_.c_str(), r.agent_id, r.tape_pitch * 1000.0, cur_id_votes_, timing, icp_log, kf_log, photo_log);
    return filtered;
  }

  std::string output_frame_, output_frame_id_;
  double output_yaw_ = 0.0;
  StepBlockOutput output_{ImuLevel{}, false};
  ImuLevelFilter level_filter_;
  bool imu_level_enable_ = true, have_imu_ = false, last_level_valid_ = false;
  double imu_level_max_age_ = 0.5, imu_level_time_offset_ = 0.05, imu_level_kf_accel_std_ = 2;
  std::chrono::steady_clock::time_point last_imu_received_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr> agent_imu_subs_;   // by agent, agent 1 first
  std::vector<AgentYawHistory> agent_yaws_;
  std::vector<double> agent_rates_;   // yaw rate of each agent over this scan, NaN when not usable
  double agent_imu_max_gap_ = 0.1;
  double agent_yaw_rate_ = std::numeric_limits<double>::quiet_NaN();   // this scan, NaN when not usable
  std::vector<bool> agent_rate_seen_;
  double agent_yaw_outlier_deg_ = 4.0;
  int agent_yaw_rebase_frames_ = 50;   // lidar headings that agree with each other, not with the gyros, before they win
  YawOutlierWindow yaw_window_;      // of the target being processed (swapped like kf_)
  bool agent_quadrant_anchor_ = false;
  QuadrantAnchor quad_anchor_; int anchor_gap_ = 0;   // of the target being processed (swapped like kf_)
  struct ParkedAnchor {QuadrantAnchor anchor; Eigen::Vector2d xy; double age;};
  std::map<int, ParkedAnchor> parked_anchors_;         // by slot: facing of targets lost less than 60 s ago
  std::uint64_t yaw_outliers_ = 0;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr metadata_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr level_pub_;
  rclcpp::TimerBase::SharedPtr imu_watchdog_;
  PhotoParams photo_prm_;
  StepBlockKfParams kf_prm_;
  StepBlockKf kf_;
  std::string ego_odom_topic_;
  double kf_ego_accel_std_ = 0.0;
  bool kf_xy_yaw_pivot_ = false;   // KF position input: ICP centre with the sideways pull of yaw noise removed
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr ego_sub_;
  std::deque<EgoPose> ego_poses_;
  EgoPose ego_pose_;                 // pose used at the previous scan
  Eigen::Vector3d ego_ = Eigen::Vector3d::Zero();   // (dx, dy, dyaw) since the previous scan, detector axes
  bool have_ego_pose_ = false, have_ego_ = false, ego_seen_ = false;
  bool kf_enable_ = true;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr kf_pose_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr kf_twist_pub_;
  StepBlockIcpParams icp_prm_;
  TiltPrior tilt_;
  TriMesh mesh_;
  std::vector<int> fit_faces_;
  std::string model_stl_;
  bool icp_enable_ = true, have_icp_yaw_ = false;
  double icp_yaw_ = 0;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr icp_pose_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr icp_hits_pub_;
  StepBlockParams prm_;
  // Everything that belongs to one tracked target.
  struct Track
  {
    int slot = -1;                 // topic slot: kept for the life of the track unless its band says it is the other agent
    int agent = -1;                // 0: agent 1, 1: agent 2 (by its own band, or the one left when the other track is sure), -1: not told apart
    int id_votes = 0;              // + each frame the band read as that of agent 1, - as that of agent 2 (saturating)
    bool id_contested = false;     // last frame its band was read both ways: a track close by, or one sure of the same agent
    std::uint64_t born = 0;        // creation order, to decide which of two duplicates is newer
    int hits = 0, misses = 0;      // valid detections so far / consecutive frames without one
    bool confirmed = false;        // seen track_confirm_frames times: outputs are published
    Eigen::Vector2d xy = Eigen::Vector2d::Zero();   // last position, for association: the KF while it follows the detections, else the detection
    bool have_prior = false;
    int prior_age = 0;
    StepBlockResult prior;
    StepBlockZbaseLock zbase_lock;
    TiltPrior tilt;
    bool have_icp_yaw = false;
    double icp_yaw = 0;
    int quad_count = 0;            // consecutive frames whose facing differed from the one held
    YawOutlierWindow yaw_window;
    QuadrantAnchor quad_anchor; int anchor_gap = 0;
    StepBlockKf kf;
  };
  int quad_count_ = 0;
  int quadrant_hold_frames_ = 0;   // 0: take each frame's facing as it comes
  std::vector<Track> tracks_;
  std::uint64_t track_counter_ = 0;
  int max_targets_ = 4;
  int track_confirm_frames_ = 3;   // valid detections before a new target is output
  int track_drop_frames_ = 10;     // consecutive missed frames before a target is given up
  double track_min_separation_ = 0.15;   // [m] two detections closer than this are the same block
  double track_id_recheck_range_ = 0.4;  // [m] tracks closer together than this may have changed places: their bands are read again
  int cur_slot_ = 0, cur_id_votes_ = 0;
  bool cur_publish_ = false, cur_primary_ = false;
  Cloud acc_tape_, acc_lower_, acc_upper_, acc_edges_, acc_hits_;
  visualization_msgs::msg::MarkerArray marker_acc_;
  std::vector<rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr> slot_pose_pubs_;
  std::vector<rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr> slot_icp_pubs_, slot_kf_pose_pubs_;
  std::vector<rclcpp::Publisher<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr> slot_kf_twist_pubs_;
  bool timing_log_ = false, debug_gate_log_ = false;
  double last_stamp_ = 0.0;
  std::string input_topic_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr tape_pub_, lower_pub_,
    upper_pub_, edges_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;
};

}  // namespace ouster_cluster

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ouster_cluster::StepBlockNode>());
  rclcpp::shutdown();
  return 0;
}
