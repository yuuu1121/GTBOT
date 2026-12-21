// Deterministic bag evaluation: storage and serialization only, no ROS node or DDS.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <ctime>
#include <fstream>
#include <filesystem>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <numeric>
#include <stdexcept>
#include <string>
#include <vector>

#include <std_msgs/msg/string.hpp>
#include "ouster_cluster/agent_imu.hpp"
#include "ouster_cluster/imu_leveling.hpp"
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rosbag2_cpp/readers/sequential_reader.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include "ouster_cluster/ouster_convert.hpp"
#include "ouster_cluster/step_block_kf.hpp"
#include "ouster_cluster/step_block_photo.hpp"

namespace ouster_cluster
{
// ponytail: Keep this local converter identical to the node until a shared ROS
// bridge is authorized; the detector header remains independent of ROS types.
static OrganizedCloud organizedFromMsg(const sensor_msgs::msg::PointCloud2 & msg)
{
  OrganizedCloud out;
  using Field = sensor_msgs::msg::PointField;
  if (fieldDatatype(msg, "x") != Field::FLOAT32 ||
    fieldDatatype(msg, "y") != Field::FLOAT32 ||
    fieldDatatype(msg, "z") != Field::FLOAT32 ||
    fieldDatatype(msg, "reflectivity") != Field::UINT16 ||
    msg.width == 0 || msg.height == 0 || msg.point_step == 0)
  {
    return out;
  }
  const std::size_t row_bytes = static_cast<std::size_t>(msg.width) * msg.point_step;
  if (msg.row_step < row_bytes ||
    static_cast<std::size_t>(msg.row_step) * msg.height > msg.data.size())
  {
    return out;
  }
  for (const auto & field : msg.fields) {
    if ((field.name == "x" || field.name == "y" || field.name == "z") &&
      static_cast<std::size_t>(field.offset) + sizeof(float) > msg.point_step)
    {
      return out;
    }
    if (field.name == "reflectivity" &&
      static_cast<std::size_t>(field.offset) + sizeof(uint16_t) > msg.point_step)
    {
      return out;
    }
  }
  sensor_msgs::msg::PointCloud2 packed;
  const sensor_msgs::msg::PointCloud2 * source = &msg;
  const uint16_t endian_probe = 1;
  const bool host_big = *reinterpret_cast<const uint8_t *>(&endian_probe) == 0;
  if (msg.row_step != row_bytes || msg.is_bigendian != host_big) {
    packed = msg;
    packed.row_step = static_cast<uint32_t>(row_bytes);
    packed.data.resize(row_bytes * msg.height);
    for (std::size_t row = 0; row < msg.height; ++row) {
      std::copy_n(msg.data.begin() + row * msg.row_step, row_bytes,
        packed.data.begin() + row * row_bytes);
    }
    if (msg.is_bigendian != host_big) {
      for (std::size_t i = 0; i < static_cast<std::size_t>(msg.width) * msg.height; ++i) {
        for (const auto & field : msg.fields) {
          const std::size_t bytes = field.name == "reflectivity" ? 2 :
            ((field.name == "x" || field.name == "y" || field.name == "z") ? 4 : 0);
          if (bytes != 0) {
            auto first = packed.data.begin() + i * msg.point_step + field.offset;
            std::reverse(first, first + bytes);
          }
        }
      }
      packed.is_bigendian = host_big;
    }
    source = &packed;
  }
  out.width = static_cast<int>(msg.width);
  out.height = static_cast<int>(msg.height);
  const std::size_t n = static_cast<std::size_t>(msg.width) * msg.height;
  out.x.resize(n); out.y.resize(n); out.z.resize(n);
  out.refl.resize(n); out.range.resize(n); out.valid.resize(n);
  sensor_msgs::PointCloud2ConstIterator<float> x(*source, "x"), y(*source, "y"),
    z(*source, "z");
  sensor_msgs::PointCloud2ConstIterator<uint16_t> refl(*source, "reflectivity");
  for (std::size_t i = 0; i < n; ++i, ++x, ++y, ++z, ++refl) {
    out.x[i] = *x; out.y[i] = *y; out.z[i] = *z;
    out.refl[i] = static_cast<float>(*refl);
    out.range[i] = std::sqrt(*x * *x + *y * *y + *z * *z);
    out.valid[i] = std::isfinite(*x) && std::isfinite(*y) && std::isfinite(*z) &&
      out.range[i] > 0.0f;
  }
  return out;
}

}  // namespace ouster_cluster

namespace
{
namespace oc = ouster_cluster;
using Message = sensor_msgs::msg::PointCloud2;
constexpr double degrees = 180.0 / M_PI;

// Yaw rate of the target from its own IMU for the frame being processed (NaN: not available).
static double g_agent_yaw_rate = std::numeric_limits<double>::quiet_NaN();

struct Options
{
  bool agent_quadrant_anchor = false;
  std::string agent_imu_topic = "/agent1/imu/data_filtered";
  double imu_level_time_offset_s = 0.05, imu_level_kf_accel_std = 2;
  bool imu_level_enable = true;
  double imu_level_tau_s = 2.0, imu_level_max_age_s = 0.5;
  std::string imu_topic = "/ouster/imu";
  oc::StepBlockParams params;
  oc::StepBlockKfParams kf_params;
  oc::PhotoParams photo_params;
  // h70 target (the only print in use): 70/70 mm steps, brightness yaw off. Struct defaults stay v3 for the synthetic tests.
  Options() {params.low_h = 0.07; params.up_h = 0.07; photo_params.enable = false;}
  bool kf_enabled = true, kf_requested = false;
  double segment_start = 0, segment_end = std::numeric_limits<double>::infinity();
  oc::StepBlockIcpParams icp_params;
  double icp_tilt_prior_std_deg = 3.0;
  double zbase_override = std::numeric_limits<double>::quiet_NaN();  // diagnostic: replace the detector zbase fed to the ICP
  std::string model_stl, edge_dump, face_dump, yaw_profile_dump;
  std::vector<std::size_t> yaw_profile_frames;
  bool icp_requested = false, icp_disabled = false;
  std::string bag, csv, input_topic = "/ouster/points";
  bool debug_gate_log = false, timing_log = false, help = false;
};

void parameter(Options & options, const std::string & key, const std::string & value)
{
  auto & p = options.params;
  const std::map<std::string, double *> doubles{
    {"imu_level_time_offset_s", &options.imu_level_time_offset_s},
    {"imu_level_kf_accel_std", &options.imu_level_kf_accel_std},
    {"imu_level_tau_s", &options.imu_level_tau_s},
    {"imu_level_max_age_s", &options.imu_level_max_age_s},
    {"photo_power", &options.photo_params.power},
    {"photo_sigma_col", &options.photo_params.sigma_col},
    {"photo_noise", &options.photo_params.noise},
    {"photo_contrast_sigma", &options.photo_params.contrast_sigma},
    {"photo_band_lo_mm", &options.photo_params.band_lo_mm},
    {"photo_band_hi_mm", &options.photo_params.band_hi_mm},
    {"photo_yaw_sigma_deg", &options.photo_params.yaw_sigma_deg},
    {"kf_accel_std", &options.kf_params.accel_std},
    {"kf_alpha_std", &options.kf_params.alpha_std},
    {"kf_imu_rate_bias_std", &options.kf_params.imu_rate_bias_std},
    {"kf_admission_alpha_std", &options.kf_params.admission_alpha_std},
    {"kf_accel_std_min", &options.kf_params.accel_std_min},
    {"kf_alpha_std_min", &options.kf_params.alpha_std_min},
    {"kf_position_floor", &options.kf_params.position_floor},
    {"kf_yaw_floor_deg", &options.kf_params.yaw_floor_deg},
    {"kf_z_tau_s", &options.kf_params.z_tau_s},
    {"kf_tilt_tau_s", &options.kf_params.tilt_tau_s},
    {"kf_gate_chi2", &options.kf_params.gate_chi2},
    {"support_tilt_roll_deg", &options.icp_params.support_tilt_roll_deg},
    {"support_tilt_pitch_deg", &options.icp_params.support_tilt_pitch_deg},
    {"support_tilt_std_deg", &options.icp_params.support_tilt_std_deg},
    {"support_tilt_limit_deg", &options.icp_params.support_tilt_limit_deg},
    {"tilt_process_std_deg", &options.icp_params.tilt_process_std_deg},
    {"sigma_r", &options.icp_params.sigma_r},
    {"angular_floor_deg", &options.icp_params.angular_floor_deg},
    {"surface_floor", &options.icp_params.surface_floor},
    {"huber_delta", &options.icp_params.huber_delta},
    {"sigma_r_incidence_exp", &options.icp_params.sigma_r_incidence_exp},
    {"max_incidence_deg", &options.icp_params.max_incidence_deg},
    {"grazing_soft_deg", &options.icp_params.grazing_soft_deg},
    {"grazing_soft_gain", &options.icp_params.grazing_soft_gain},
    {"edge_weight_L", &options.icp_params.edge_weight_L},
    {"edge_lambda_sil", &options.icp_params.edge_lambda_sil},
    {"edge_lambda_cor", &options.icp_params.edge_lambda_cor},
    {"edge_lambda_row", &options.icp_params.edge_lambda_row},
    {"edge_L_row", &options.icp_params.edge_L_row},
    {"edge_alpha0_deg", &options.icp_params.edge_alpha0_deg},
    {"silhouette_gate", &options.icp_params.silhouette_gate},
    {"yaw_info_min", &options.icp_params.yaw_info_min},
    {"icp_tilt_prior_std_deg", &options.icp_tilt_prior_std_deg},
    {"zbase_override", &options.zbase_override},
    {"anchor_refl_min", &p.anchor_refl_min},
    {"anchor_cluster_tol", &p.anchor_cluster_tol},
    {"anchor_z_percentile", &p.anchor_z_percentile},
    {"roi_half", &p.roi_half},
    {"roi_range_behind", &p.roi_range_behind},
    {"roi_range_depth", &p.roi_range_depth},
    {"roi_z_cap", &p.roi_z_cap},
    {"edge_tau", &p.edge_tau},
    {"prior_gate_xy", &p.prior_gate_xy},
    {"warm_rms_ok", &p.warm_rms_ok},
    {"low_h", &p.low_h},
    {"up_h", &p.up_h},
    {"low_side", &p.low_side},
    {"up_side", &p.up_side},
    {"trim", &p.trim},
    {"fit_cap", &p.fit_cap},
    {"label_min_margin_deg", &p.label_min_margin_deg},
    {"max_fit_rms", &p.max_fit_rms},
    {"gate_low_width_min", &p.gate_low_width_min},
    {"gate_tape_r2_min", &p.gate_tape_r2_min},
    {"ring_narrow_ratio", &p.ring_narrow_ratio},
    {"lower_footprint_tol", &p.lower_footprint_tol},
    {"upper_outline_tol", &p.upper_outline_tol},
    {"ring_stray_gap", &p.ring_stray_gap},
    {"upper_ring_width_max", &p.upper_ring_width_max},
    {"gate_offset_min", &p.gate_offset_min},
    {"tape_gap_refl_max", &p.tape_gap_refl_max},
    {"gate_offset_max", &p.gate_offset_max},
    {"roi_half_near", &p.roi_half_near},
    {"roi_near_range", &p.roi_near_range},
    {"tape_overlap", &p.tape_overlap},
    {"gate_low_width_max", &p.gate_low_width_max},
    {"gate_width_ratio_min", &p.gate_width_ratio_min},
    {"gate_width_ratio_max", &p.gate_width_ratio_max},
    {"pin_inside", &p.pin_inside},
    {"preprocess_max_range", &p.preprocess.max_range},
    {"preprocess_z_min", &p.preprocess.z_min},
    {"preprocess_z_max", &p.preprocess.z_max},
    {"preprocess_voxel_leaf", &p.preprocess.voxel_leaf},
  };
  const std::map<std::string, int *> integers{
    {"photo_min_face_cols", &options.photo_params.min_face_cols},
    {"photo_trim_cols", &options.photo_params.trim_cols},
    {"icp_cov_model", &options.icp_params.cov_model},
    {"kf_reset_frames", &options.kf_params.reset_frames},
    {"anchor_min_points", &p.anchor_min_points},
    {"edge_mode", &p.edge_mode},
    {"prior_max_age", &p.prior_max_age},
    {"zbase_lock_frames", &p.zbase_lock_frames},
    {"zbase_lock_max_age", &p.zbase_lock_max_age},
    {"min_above_pts", &p.min_above_pts},
    {"min_low_pts", &p.min_low_pts},
    {"min_up_pts", &p.min_up_pts},
  };
  std::size_t used = 0;
  if (const auto found = doubles.find(key); found != doubles.end()) {
    const double number = std::stod(value, &used);
    if (used != value.size() || !std::isfinite(number)) {
      throw std::invalid_argument("invalid numeric parameter: " + key);
    }
    *found->second = number;
  } else if (const auto found = integers.find(key); found != integers.end()) {
    const int number = std::stoi(value, &used);
    if (used != value.size()) {throw std::invalid_argument("invalid integer parameter: " + key);}
    *found->second = number;
  } else if (key == "imu_level_enable") {
    if (value != "true" && value != "false" && value != "1" && value != "0") {
      throw std::invalid_argument("invalid boolean parameter: " + key);
    }
    options.imu_level_enable = value == "true" || value == "1";
  } else if (key == "agent_quadrant_anchor") {options.agent_quadrant_anchor = value == "true" || value == "1";
  } else if (key == "band_split_rings") {
    if (value != "true" && value != "false" && value != "1" && value != "0") {
      throw std::invalid_argument("invalid boolean parameter: " + key);
    }
    options.params.band_split_rings = value == "true" || value == "1";
  } else if (key == "zbase_pin_enable") {
    if (value != "true" && value != "false" && value != "1" && value != "0") {
      throw std::invalid_argument("invalid boolean parameter: " + key);
    }
    options.params.zbase_pin_enable = value == "true" || value == "1";
  } else if (key == "imu_topic") {options.imu_topic = value;
  } else if (key == "photo_yaw_enable") {
    if (value != "true" && value != "false" && value != "1" && value != "0") {
      throw std::invalid_argument("invalid boolean parameter: " + key);
    }
    options.photo_params.enable = value == "true" || value == "1";
  } else if (key == "collect_diagnostics" || key == "support_tilt_enable") {
    if (value != "true" && value != "false" && value != "1" && value != "0") {
      throw std::invalid_argument("invalid boolean parameter: " + key);
    }
    (key == "collect_diagnostics" ? options.icp_params.collect_diagnostics :
      options.icp_params.support_tilt_enable) = value == "true" || value == "1";
  } else if (key == "quadrant_mode") {
    if (value != "detector" && value != "cost") {throw std::invalid_argument("quadrant_mode requires detector/cost");}
    options.icp_params.quadrant_mode = value;
  } else if (key == "bracket_gate_mode") {
    if (value != "off" && value != "auto") {throw std::invalid_argument("bracket_gate_mode requires off/auto");}
    options.icp_params.bracket_gate_mode = value;
  } else if (key == "tilt_mode") {
    if (value != "estimate" && value != "frozen") {throw std::invalid_argument("tilt_mode requires estimate/frozen");}
    options.icp_params.tilt_mode = value;
  } else if (key == "icp_silhouette" || key == "icp_silhouette_always_on" || key == "extent_term" || key == "bracket_hinge_penalty" || key == "icp_edge_transition_guard") {
    if (value != "true" && value != "false" && value != "1" && value != "0") {
      throw std::invalid_argument("invalid boolean parameter: " + key);
    }
    (key == "icp_silhouette" ? options.icp_params.silhouette_enable :
      key == "icp_silhouette_always_on" ? options.icp_params.silhouette_always_on :
      key == "extent_term" ? options.icp_params.extent_enable :
      key == "bracket_hinge_penalty" ? options.icp_params.bracket_hinge_penalty : options.icp_params.edge_transition_guard) =
      value == "true" || value == "1";
  } else if (key == "input_topic") {
    options.input_topic = value;
  } else if (key == "debug_gate_log" || key == "timing_log") {
    if (value != "true" && value != "false" && value != "1" && value != "0") {
      throw std::invalid_argument("invalid boolean parameter: " + key);
    }
    (key == "debug_gate_log" ? options.debug_gate_log : options.timing_log) =
      value == "true" || value == "1";
  } else {
    throw std::invalid_argument("unknown parameter: " + key);
  }
}

Options arguments(int argc, char ** argv)
{
  Options options;
  if (argc == 2 && std::string(argv[1]) == "--help") {options.help = true; return options;}
  if (argc < 2) {throw std::invalid_argument("bag directory required; use --help");}
  options.bag = argv[1];
  for (int i = 2; i < argc; ++i) {
    const std::string flag = argv[i];
    if (flag == "--help") {options.help = true; continue;}
    if (flag == "--kf") {options.kf_enabled = true; options.kf_requested = true; continue;}
    if (flag == "--no-kf") {options.kf_enabled = false; options.kf_requested = false; continue;}
    if (flag == "--icp") {options.icp_requested = true; continue;}
    if (flag == "--no-icp") {options.icp_disabled = true; continue;}
    if (flag != "--edge-dump" && flag != "--face-dump" && flag != "--yaw-profile-dump" && flag != "--yaw-profile-frames" && flag != "--segment" && flag != "--model-stl" && flag != "--edge-mode" && flag != "--param" && flag != "--csv") {
      throw std::invalid_argument("unknown option: " + flag);
    }
    if (++i >= argc) {throw std::invalid_argument("missing value for " + flag);}
    const std::string value = argv[i];
    if (flag == "--edge-dump") {options.edge_dump = value;}
    else if (flag == "--face-dump") {options.face_dump = value;}
    else if (flag == "--yaw-profile-dump") {options.yaw_profile_dump = value;}
    else if (flag == "--yaw-profile-frames") {
      std::size_t start = 0;
      while (start < value.size()) {
        const auto end = value.find(',', start);
        const auto token = value.substr(start, end - start);
        std::size_t used = 0; const auto frame = std::stoul(token, &used);
        if (used != token.size()) {throw std::invalid_argument("invalid profile frame");}
        options.yaw_profile_frames.push_back(frame);
        if (end == std::string::npos) {break;}
        start = end + 1;
      }
    }
    else if (flag == "--segment") {
      const auto colon = value.find(':');
      if (colon == std::string::npos) {throw std::invalid_argument("--segment requires a:b seconds");}
      std::size_t a = 0, b = 0;
      options.segment_start = std::stod(value.substr(0, colon), &a);
      options.segment_end = std::stod(value.substr(colon + 1), &b);
      if (a != colon || b != value.size() - colon - 1 ||
        !std::isfinite(options.segment_start) || !std::isfinite(options.segment_end) ||
        options.segment_start < 0 || options.segment_end <= options.segment_start)
      {throw std::invalid_argument("--segment requires finite 0 <= a < b");}
    }
    else if (flag == "--edge-mode") {parameter(options, "edge_mode", value);}
    else if (flag == "--model-stl") {options.model_stl = value; options.icp_requested = true;}
    else if (flag == "--csv") {options.csv = value;}
    else {
      const auto equal = value.find('=');
      if (equal == std::string::npos) {throw std::invalid_argument("--param requires key=value");}
      parameter(options, value.substr(0, equal), value.substr(equal + 1));
    }
  }
  if (options.params.edge_mode < 0 || options.params.edge_mode > 2) {
    throw std::invalid_argument("edge_mode must be 0, 1, or 2");
  }
  if (!options.photo_params.valid()) {throw std::invalid_argument("invalid photo yaw parameters");}
  if (!options.kf_params.valid()) {throw std::invalid_argument("invalid KF noise/gate/reset parameters");}
  if (options.kf_requested && options.icp_disabled) {throw std::invalid_argument("--kf requires ICP");}
  return options;
}

// Storage/serialization are independent of the detector callback so another
// estimator (e.g. the ICP stage) can reuse this ordered, lossless frame loop.
template<typename Callback>
std::size_t forEachFrame(const Options & options, Callback callback)
{
  rosbag2_cpp::readers::SequentialReader reader;
#if __has_include(<rosbag2_storage/storage_options.hpp>)
  rosbag2_storage::StorageOptions storage;
#else  // Foxy: StorageOptions lives in rosbag2_cpp and needs an explicit storage plugin
  rosbag2_cpp::StorageOptions storage;
  storage.storage_id = "sqlite3";
#endif
  storage.uri = options.bag;
  reader.open(storage, {"cdr", "cdr"});
  const int64_t bag_start = std::chrono::duration_cast<std::chrono::nanoseconds>(
    reader.get_metadata().starting_time.time_since_epoch()).count();
  const auto topics = reader.get_all_topics_and_types();
  const auto topic = std::find_if(topics.begin(), topics.end(), [&](const auto & item) {
      return item.name == options.input_topic;
    });
  if (topic == topics.end() || topic->type != "sensor_msgs/msg/PointCloud2") {
    throw std::runtime_error("PointCloud2 topic not found: " + options.input_topic);
  }
  if (options.imu_level_tau_s < 0 || options.imu_level_max_age_s <= 0 ||
    options.imu_level_time_offset_s < 0 || options.imu_level_time_offset_s > options.imu_level_max_age_s ||
    options.imu_level_kf_accel_std < 0) {
    throw std::invalid_argument("IMU tau/accel must be nonnegative; 0 <= offset <= positive max age");
  }
  oc::ImuLevelFilter level_filter(options.imu_level_tau_s, options.imu_level_max_age_s);
  std::vector<sensor_msgs::msg::Imu> imu_samples, agent_samples;
  oc::AgentYawHistory agent_yaw(0.1);
  std::size_t agent_index = 0;
  // Read only the small IMU/metadata streams first, then interpolate at each
  // cloud stamp. Never retain point-cloud frames or extrapolate gyro motion.
  {
    rosbag2_cpp::readers::SequentialReader imu_reader;
    imu_reader.open(storage, {"cdr", "cdr"});
    imu_reader.set_filter(rosbag2_storage::StorageFilter{{options.imu_topic, "/ouster/metadata", options.agent_imu_topic}});
    rclcpp::Serialization<sensor_msgs::msg::Imu> imu_serialization;
    rclcpp::Serialization<std_msgs::msg::String> metadata_serialization;
    bool metadata_loaded = false;
    while (imu_reader.has_next()) {
      const auto stored = imu_reader.read_next();
      rclcpp::SerializedMessage serialized(*stored->serialized_data);
      if (stored->topic_name == options.imu_topic) {
        sensor_msgs::msg::Imu sample;
        imu_serialization.deserialize_message(&serialized, &sample);
        imu_samples.push_back(sample);
      } else if (stored->topic_name == options.agent_imu_topic) {
        sensor_msgs::msg::Imu sample;
        imu_serialization.deserialize_message(&serialized, &sample);
        agent_samples.push_back(sample);
      } else {
        std_msgs::msg::String metadata;
        metadata_serialization.deserialize_message(&serialized, &metadata);
        metadata_loaded = level_filter.metadata(metadata.data) || metadata_loaded;
      }
    }
    std::cerr << (metadata_loaded ? "IMU metadata rotation loaded" :
      "IMU metadata unavailable: using Ouster default imu->lidar diag(-1,-1,1)") << '\n';
  }
  std::stable_sort(imu_samples.begin(), imu_samples.end(), [](const auto & a, const auto & b) {
    return oc::imuStamp(a.header.stamp) < oc::imuStamp(b.header.stamp);
  });
  std::size_t imu_index = 0;
  double previous_level_stamp = 0;
  reader.set_filter(rosbag2_storage::StorageFilter{{options.input_topic}});
  rclcpp::Serialization<Message> serialization;
  std::size_t frame = 0;
  while (reader.has_next()) {
    const auto stored = reader.read_next();
    rclcpp::SerializedMessage serialized(*stored->serialized_data);
    Message message;
    serialization.deserialize_message(&serialized, &message);
    const double stamp = oc::imuStamp(message.header.stamp) + options.imu_level_time_offset_s;
    while (imu_index < imu_samples.size() && (imu_index == 0 ||
      oc::imuStamp(imu_samples[imu_index - 1].header.stamp) < stamp)) {
      level_filter.add(imu_samples[imu_index++]);
    }
    const double imu_yaw_rate = options.imu_level_enable ? level_filter.targetYawRate(previous_level_stamp, stamp) :
      std::numeric_limits<double>::quiet_NaN();
    // As the live node: samples that have arrived by the time the cloud is processed (~0.1 s late).
    while (agent_index < agent_samples.size() && oc::imuStamp(agent_samples[agent_index].header.stamp) < stamp + 0.1) {
      const auto & q = agent_samples[agent_index++];
      agent_yaw.add(oc::imuStamp(q.header.stamp), q.orientation.x, q.orientation.y, q.orientation.z, q.orientation.w);
    }
    g_agent_yaw_rate = agent_yaw.rate(previous_level_stamp, stamp);
    previous_level_stamp = stamp;
    auto level = level_filter.at(stamp);
    level.valid = options.imu_level_enable && level.valid;
    double level_us = 0, level_cpu_us = 0;
    if (level.valid) {
      const auto start = std::chrono::steady_clock::now();
      timespec cpu_start{}, cpu_end{};
      clock_gettime(CLOCK_THREAD_CPUTIME_ID, &cpu_start);
      message = oc::levelCloud(std::move(message), level.roll, level.pitch);
      clock_gettime(CLOCK_THREAD_CPUTIME_ID, &cpu_end);
      level_cpu_us = (cpu_end.tv_sec - cpu_start.tv_sec) * 1e6 + (cpu_end.tv_nsec - cpu_start.tv_nsec) * 1e-3;
      level_us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - start).count();
    }
    callback(frame++, message, (stored->recv_timestamp - bag_start) * 1e-9, level, level_us, level_cpu_us, imu_yaw_rate);
  }
  return frame;
}

struct Moments {double mean = 0.0, stddev = 0.0;};
Moments moments(const std::vector<double> & values)
{
  Moments result;
  if (values.empty()) {return result;}
  result.mean = std::accumulate(values.begin(), values.end(), 0.0) / values.size();
  for (const double value : values) {result.stddev += (value - result.mean) * (value - result.mean);}
  result.stddev = std::sqrt(result.stddev / values.size());
  return result;
}

struct Measurements
{
  std::vector<double> x, y, z, yaw, us;
  std::vector<int64_t> stamps;

  void record(int64_t stamp, const oc::StepBlockResult & result)
  {
    us.push_back(result.timings.total_us);
    if (!result.valid) {return;}
    x.push_back(result.base_center.x()); y.push_back(result.base_center.y());
    z.push_back(result.base_center.z()); yaw.push_back(result.yaw_h); stamps.push_back(stamp);
  }

  void print(std::size_t frames, const char * label = "detector") const
  {
    std::cout << "input frames=" << frames << " poses=" << x.size() << '\n';
    if (!x.empty()) {
      for (const auto & item : {std::make_pair("x", &x), {"y", &y}, {"z", &z}}) {
        const auto stats = moments(*item.second);
        std::cout << item.first << '=' << std::showpos << std::fixed << std::setprecision(4)
                  << stats.mean << std::noshowpos << "±" << std::setprecision(1)
                  << stats.stddev * 1000.0 << "mm  ";
      }
      std::cout << '\n';
      double sine = 0.0, cosine = 0.0;
      for (const double angle : yaw) {sine += std::sin(angle); cosine += std::cos(angle);}
      const double centre = std::atan2(sine, cosine);
      std::vector<double> deviations;
      double max_deviation = 0.0;
      std::size_t quadrant = 0, outliers = 0;
      const double mx = oc::stepBlockPercentile(x, 0.5), my = oc::stepBlockPercentile(y, 0.5);
      for (std::size_t i = 0; i < yaw.size(); ++i) {
        const double delta = std::remainder(yaw[i] - centre, 2 * M_PI);
        deviations.push_back(delta);
        max_deviation = std::max(max_deviation, std::abs(delta));
        const int axis = static_cast<int>(std::nearbyint((yaw[i] - centre) / M_PI_2));
        if (axis % 4 == 0) {++quadrant;}
        if (std::hypot(x[i] - mx, y[i] - my) > 0.05) {++outliers;}
      }
      std::cout << "heading=" << std::setprecision(1) << centre * degrees
                << " deg  std=" << std::setprecision(2) << moments(deviations).stddev * degrees
                << " deg  max|dev|=" << std::setprecision(1) << max_deviation * degrees << " deg\n"
                << "quadrant consistency: " << quadrant << '/' << yaw.size()
                << " frames on the dominant heading\n"
                << "outliers (>5 cm from median xy): " << outliers << '\n';
      if (stamps.size() > 1 && stamps.back() > stamps.front()) {
        std::cout << "pose rate (header stamps) = " << std::setprecision(1)
                  << (stamps.size() - 1) * 1e9 / (stamps.back() - stamps.front()) << " Hz\n";
      }
    }
    std::cout << label << " time: mean=" << std::fixed << std::setprecision(1) << moments(us).mean
              << "us p95=" << oc::stepBlockPercentile(us, 0.95) << "us\n";
  }
};


struct KfFrame
{
  std::size_t frame;
  double time, us;
  oc::StepBlockIcpResult icp;
  oc::StepBlockKfResult kf;
};

// A centered two-second moving mean, clipped at segment boundaries, separates
// slow drift from residual jitter. Only consecutive input frames form differences.
void printKfStaticMetrics(const std::vector<double> & values,
  const std::vector<double> & times, const std::vector<std::size_t> & frames,
  const char * axis, double scale)
{
  std::vector<double> differences, residuals, trend;
  for (std::size_t i = 0; i < values.size(); ++i) {
    if (i && frames[i] == frames[i - 1] + 1) {differences.push_back(values[i] - values[i - 1]);}
    double sum = 0; std::size_t count = 0;
    for (std::size_t j = 0; j < values.size(); ++j) {
      if (times[j] >= times[i] - 1 && times[j] < times[i] + 1) {sum += values[j]; ++count;}
    }
    trend.push_back(sum / count); residuals.push_back(values[i] - trend.back());
  }
  const auto range = std::minmax_element(trend.begin(), trend.end());
  std::cout << "KF static axis=" << axis << " jitter=" << moments(differences).stddev * scale / std::sqrt(2.0)
            << " detrended_std=" << moments(residuals).stddev * scale
            << " drift_range=" << (*range.second - *range.first) * scale << '\n';
}

void printKfSummary(const std::vector<KfFrame> & rows, double begin, double end)
{
  std::vector<double> x, y, yaw, speed, vx, vy, omega, runtime, times;
  std::vector<std::size_t> sample_frames;
  std::size_t frames = 0, valid = 0, rejected = 0, divergent = 0;
  for (const auto & row : rows) {
    if (row.time < begin || row.time >= end) {continue;}
    ++frames; rejected += row.kf.rejected; runtime.push_back(row.us);
    if (!row.kf.valid) {continue;}
    ++valid;
    if (!row.kf.t.allFinite() || !std::isfinite(row.kf.yaw) || !row.kf.pose_cov.allFinite() ||
      (row.icp.valid && ((row.kf.t.head<2>() - row.icp.t.head<2>()).norm() > 1 ||
      std::abs(oc::stepKfWrap(row.kf.yaw - row.icp.yaw)) > M_PI / 2))) {++divergent;}
    if (frames <= 30) {continue;}
    x.push_back(row.kf.t.x()); y.push_back(row.kf.t.y()); yaw.push_back(row.kf.yaw);
    times.push_back(row.time); sample_frames.push_back(row.frame);
    vx.push_back(row.kf.vx); vy.push_back(row.kf.vy);
    speed.push_back(std::hypot(row.kf.vx, row.kf.vy)); omega.push_back(row.kf.omega * degrees);
  }
  std::cout << std::fixed << std::setprecision(6) << "KF segment [" << begin << ',' << end << ")s frames=" << frames
            << " valid=" << valid << " after30=" << x.size() << " rejects=" << rejected
            << " reject_pct=" << (frames ? 100.0 * rejected / frames : 0)
            << " divergences=" << divergent << " mean_us=" << moments(runtime).mean << '\n';
  if (x.empty()) {std::cout << "KF segment: insufficient valid samples after 30 frames\n"; return;}
  double sine = 0, cosine = 0;
  for (double angle : yaw) {sine += std::sin(angle); cosine += std::cos(angle);}
  const double centre = std::atan2(sine, cosine);
  for (double & angle : yaw) {angle = oc::stepKfWrap(angle - centre) * degrees;}
  std::cout << std::setprecision(6) << "KF std_x_mm=" << moments(x).stddev * 1000
            << " std_y_mm=" << moments(y).stddev * 1000 << " std_yaw_deg=" << moments(yaw).stddev
            << " mean_speed_mps=" << moments(speed).mean << " mean_vx_mps=" << moments(vx).mean << " mean_vy_mps=" << moments(vy).mean
            << " mean_omega_degps=" << moments(omega).mean << '\n';
  // Unwrap for local differences and trend calculations, including yaw wrap crossings.
  for (std::size_t i = 1; i < yaw.size(); ++i) {
    yaw[i] = yaw[i - 1] + oc::stepKfWrap((yaw[i] - yaw[i - 1]) / degrees) * degrees;
  }
  printKfStaticMetrics(x, times, sample_frames, "x_mm", 1000);
  printKfStaticMetrics(y, times, sample_frames, "y_mm", 1000);
  printKfStaticMetrics(yaw, times, sample_frames, "yaw_deg", 1);
}

void printKfLag(const std::vector<KfFrame> & rows)
{
  // Compare original frame indices; gaps never collapse the time axis.
  double best = -2; int delay = 0; std::size_t pairs = 0;
  for (int lag = -10; lag <= 10; ++lag) {
    std::vector<double> a, b;
    for (std::size_t i = 0; i < rows.size(); ++i) {
      const auto j = static_cast<std::ptrdiff_t>(i) + lag;
      if (j < 0 || j >= static_cast<std::ptrdiff_t>(rows.size())) {continue;}
      const auto & r = rows[i]; const auto & shifted = rows[j];
      if (r.time < 30 || r.time >= 70 || shifted.time < 30 || shifted.time >= 70 ||
        !r.icp.valid || !shifted.kf.valid) {continue;}
      a.push_back(r.icp.t.x()); b.push_back(shifted.kf.t.x());
    }
    if (a.size() < 30) {continue;}
    const double ma = moments(a).mean, mb = moments(b).mean;
    double aa = 0, bb = 0, ab = 0;
    for (std::size_t i = 0; i < a.size(); ++i) {
      aa += std::pow(a[i] - ma, 2); bb += std::pow(b[i] - mb, 2); ab += (a[i] - ma) * (b[i] - mb);
    }
    if (aa * bb <= 1e-20) {continue;}
    const double correlation = ab / std::sqrt(aa * bb);
    if (correlation > best) {best = correlation; delay = lag; pairs = a.size();}
  }
  double max_position = 0, max_yaw = 0, max_cv_position = 0;
  std::size_t motion_pairs = 0, cv_pairs = 0;
  int turn_end = -1;
  for (std::size_t i = 0; i < rows.size(); ++i) {
    const auto & r = rows[i];
    if (r.time < 30 || r.time >= 70 || !r.icp.valid || !r.kf.valid) {continue;}
    ++motion_pairs;
    const double error = (r.kf.t.head<2>() - r.icp.t.head<2>()).norm();
    max_position = std::max(max_position, error);
    max_yaw = std::max(max_yaw, std::abs(oc::stepKfWrap(r.kf.yaw - r.icp.yaw)) * degrees);
    // Five-frame one-sided slopes reduce single-frame ICP jitter. CV selection
    // uses only ICP: speed >= 0.05 m/s and acceleration <= 0.15 m/s².
    if (i < 10 || !rows[i - 5].icp.valid || !rows[i - 10].icp.valid) {continue;}
    const auto & a = rows[i - 10]; const auto & b = rows[i - 5];
    const double dt1 = b.time - a.time, dt2 = r.time - b.time;
    if (dt1 <= 0 || dt2 <= 0) {continue;}
    const Eigen::Vector2d v1 = (b.icp.t.head<2>() - a.icp.t.head<2>()) / dt1;
    const Eigen::Vector2d v2 = (r.icp.t.head<2>() - b.icp.t.head<2>()) / dt2;
    if (v2.norm() >= .05 && (v2 - v1).norm() / (.5 * (dt1 + dt2)) <= .15) {
      ++cv_pairs; max_cv_position = std::max(max_cv_position, error);
    }
    if (std::abs(oc::stepKfWrap(r.icp.yaw - b.icp.yaw)) * degrees / dt2 > 5) {
      turn_end = static_cast<int>(i);
    }
  }
  int settling = -1;
  if (turn_end >= 0) {
    for (std::size_t i = turn_end + 1; i < rows.size(); ++i) {
      if (rows[i].icp.valid && rows[i].kf.valid &&
        std::abs(oc::stepKfWrap(rows[i].kf.yaw - rows[i].icp.yaw)) * degrees < 1) {
        settling = static_cast<int>(i) - turn_end; break;
      }
    }
  }
  std::cout << "KF lag [30,70)s delay_frames=";
  if (pairs) {std::cout << delay;} else {std::cout << "unavailable";}
  std::cout << " correlation=" << best << " pairs=" << pairs << " motion_pairs=" << motion_pairs
            << " max_xy_mm=" << max_position * 1000 << " max_yaw_deg=" << max_yaw
            << " cv_pairs=" << cv_pairs << " max_cv_xy_mm=";
  if (cv_pairs) {std::cout << max_cv_position * 1000;} else {std::cout << "unavailable";}
  std::cout << " inferred_turn_end_s=" << (turn_end >= 0 ? rows[turn_end].time : -1)
            << " settling_frames=" << settling << '\n';
}

int evaluate(const Options & options)
{
  std::string model = options.model_stl;
  if (model.empty()) {
    for (const auto & candidate : {"src/ouster_cluster/models/StepBlockTarget_assem1.STL", "models/StepBlockTarget_assem1.STL"}) {
      if (std::filesystem::is_regular_file(candidate)) {model = candidate; break;}
    }
    if (model.empty()) {
      try {model = ament_index_cpp::get_package_share_directory("ouster_cluster") + "/models/StepBlockTarget_assem1.STL";}
      catch (const std::exception &) {model.clear();}
    }
  }
  const bool icp_enabled = !options.icp_disabled && !model.empty() && std::filesystem::is_regular_file(model);
  if (options.icp_requested && !icp_enabled) {throw std::runtime_error("ICP model not found: " + model);}
  if (options.kf_requested && !icp_enabled) {throw std::runtime_error("--kf requires an ICP model");}
  const bool kf_enabled = icp_enabled && options.kf_enabled;
  oc::StepBlockKf kf;
  std::vector<KfFrame> kf_rows;
  int64_t last_stamp = 0;
  oc::TriMesh mesh; std::vector<int> faces;
  if (icp_enabled) {
    mesh = oc::loadBinaryStl(model); faces = oc::selectFitFaces(mesh);
    std::cout << "ICP model triangles=" << mesh.a.size() << " fit_faces=" << faces.size() << '\n';
  }
  oc::StepBlockIcpParams icp_params = options.icp_params; icp_params.bands = options.params;
  if (icp_params.edge_weight_L > 0 && icp_params.grazing_soft_deg > 0) {
    std::cerr << "edge_weight_L>0 overrides grazing_soft_deg/gain (ignored)\n";
  }
  oc::TiltPrior tilt; tilt.cov = Eigen::Matrix2d::Identity() * std::pow(options.icp_tilt_prior_std_deg / degrees, 2);
  double previous_yaw = 0; bool have_yaw = false;
  oc::QuadrantAnchor quad_anchor; int anchor_gap = 0; std::size_t anchor_turned = 0, anchor_rebased = 0, anchor_frames = 0;
  Measurements refined;
  std::vector<double> roll, pitch, offsets, face_ratios;
  std::size_t silhouette_frames = 0;
  std::size_t ambiguous = 0, quadrant_conflicts = 0;

  std::ofstream edge_dump, face_dump, yaw_profile_dump;
  const auto open_dump = [](std::ofstream & stream, const std::string & path, const char * header) {
      if (path.empty()) {return;}
      stream.open(path);
      if (!stream) {throw std::runtime_error("cannot open diagnostic CSV: " + path);}
      stream << header << '\n' << std::setprecision(17);
    };
  open_dump(edge_dump, options.edge_dump, "frame,row,band,side,residual_mm,outer_valid,edge_id,sigma_mm");
  open_dump(face_dump, options.face_dump, "frame,index,row,col,band,excluded,hit,face_id,alpha_deg,d_sil,d_cor,d_row,s,reason");
  open_dump(yaw_profile_dump, options.yaw_profile_dump, "frame,offset_deg,cost,hits,misses,association_changes,face_ls_cost,brackets_off_cost,range_fixed_sigma_cost,range_propagated_cost,transitions");
  icp_params.collect_diagnostics = icp_params.collect_diagnostics || !options.edge_dump.empty() || !options.face_dump.empty();
  std::ofstream csv;
  if (!options.csv.empty()) {
    csv.open(options.csv);
    if (!csv) {throw std::runtime_error("cannot open CSV: " + options.csv);}
    csv << "frame,stamp,valid,verdict,x,y,z,heading_deg,zbase,zbase_pinned,zbase_from_lock,"
        "rms,lower_count,upper_count,us,icp_valid,icp_ambiguous,icp_x,icp_y,icp_z,icp_roll_deg,icp_pitch_deg,icp_yaw_deg,icp_k,icp_n_hit,icp_n_miss,icp_n_edge,icp_rms_mm,icp_cost_margin,icp_rank,icp_us,icp_face_xy_ratio,icp_silhouette_active,icp_roll_posterior_std_deg,icp_pitch_posterior_std_deg,icp_face_scale,icp_edge_scale,icp_face_chi2_dof,icp_edge_chi2_dof,icp_face_residual_std_mm,icp_range_residual_std_mm,icp_adjacent_miss_rows,icp_adjacent_background,icp_n_extent,icp_extent_scale,icp_extent_chi2_dof,icp_n_flagged,icp_n_rejected_flagged,time_s,kf_valid,kf_x,kf_y,kf_yaw_deg,kf_vx,kf_vy,kf_omega_deg,kf_sx,kf_sy,kf_syaw_deg,kf_rejected,kf_frames_since_update,kf_us,kf_motion_factor,kf_stationary,kf_huber_weight,icp_yaw_posterior_std_deg,icp_yaw_roll_corr,icp_yaw_pitch_corr,icp_yaw_x_corr,icp_yaw_y_corr,icp_cov_legacy_yaw_std_deg,icp_cov_row_yaw_std_deg,icp_cov_col_yaw_std_deg,icp_cov_rows,icp_cov_cols,icp_diag_raw_roi,icp_diag_band1,icp_diag_band2,icp_diag_band4,icp_diag_band_excluded,icp_diag_rays,icp_diag_edge_only,icp_diag_range_miss,icp_diag_hit,icp_diag_pre_scale_k,icp_diag_post_scale_k,icp_diag_rescue_deg,icp_diag_max_abs_tilt_deg,icp_diag_support_tilt_deg,icp_diag_rejected_trials,icp_diag_margin,icp_diag_verdict,icp_diag_hypotheses,icp_cost_best_k,icp_quadrant_conflict,photo_valid,photo_reason,photo_yaw_deg,photo_w1,photo_w2,photo_ratio,kf_yaw_source,photo_us,photo_cpu_us,level_valid,level_roll_deg,level_pitch_deg,imu_roll_deg,imu_pitch_deg,level_us,level_cpu_us,level_yaw_rate_deg\n" << std::setprecision(17);
  }
  oc::StepBlockResult prior;
  oc::StepBlockZbaseLock lock;
  int prior_age = 0;
  bool have_prior = false;
  Measurements measurements;
  std::size_t segment_frames = 0, photo_valid = 0;
  std::map<std::string, std::size_t> photo_reasons;
  std::vector<double> photo_runtime, level_runtime;
  std::size_t level_valid = 0;
  bool last_level_valid = false;
  const auto frames = forEachFrame(options, [&](std::size_t frame, const Message & message, double elapsed, const oc::ImuLevel & level, double level_us, double level_cpu_us, double imu_yaw_rate) {
      if (level.valid != last_level_valid) {
        have_prior = false; prior_age = 0; tilt = {}; have_yaw = false;
        lock = {}; last_stamp = 0; kf.reset();
      }
      last_level_valid = level.valid;
      if (level.valid) {++level_valid; level_runtime.push_back(level_us);}
      const auto cloud = oc::organizedFromMsg(message);
      if (have_prior && prior_age < std::numeric_limits<int>::max()) {++prior_age;}
      auto result = oc::detectStepBlock(cloud, options.params,
        have_prior && prior_age <= options.params.prior_max_age ? &prior : nullptr, &lock);
      if (std::isfinite(options.zbase_override)) {result.zbase = options.zbase_override;}
      const int64_t stamp = static_cast<int64_t>(message.header.stamp.sec) * 1000000000LL +
        message.header.stamp.nanosec;
      const bool in_segment = elapsed >= options.segment_start && elapsed < options.segment_end;
      if (in_segment) {++segment_frames; measurements.record(stamp, result);}
      oc::StepBlockIcpResult icp;
      {
        const double dt_anchor = last_stamp == 0 ? .1 : (stamp - last_stamp) * 1e-9;
        if (options.agent_quadrant_anchor && level.valid && std::isfinite(imu_yaw_rate) && std::isfinite(g_agent_yaw_rate)) {
          quad_anchor.advance(dt_anchor * (imu_yaw_rate + g_agent_yaw_rate)); anchor_gap = 0; ++anchor_frames;
        } else if (++anchor_gap > 10) {
          quad_anchor.clear();
        } else if (std::isfinite(imu_yaw_rate)) {
          quad_anchor.advance(dt_anchor * imu_yaw_rate);   // short agent IMU dropout: lidar gyro only
        }
      }
      if (icp_enabled && result.valid) {
        icp_params.collect_yaw_profile = yaw_profile_dump.is_open() &&
          std::find(options.yaw_profile_frames.begin(), options.yaw_profile_frames.end(), frame) != options.yaw_profile_frames.end();
        icp = oc::icpStepBlock(cloud, result, mesh, faces, icp_params, tilt, have_yaw ? &previous_yaw : nullptr);
        for (const auto & d : icp.bracket_diagnostics) {
          if (edge_dump.is_open()) {edge_dump << frame << ',' << d.row << ',' << d.band << ',' << d.side
            << ',' << d.residual_mm << ',' << d.outer_valid << ',' << d.edge_id << ',' << d.sigma_mm << '\n';}
        }
        for (const auto & d : icp.face_diagnostics) {
          if (face_dump.is_open()) {face_dump << frame << ',' << d.index << ',' << d.index / cloud.width
            << ',' << d.index % cloud.width << ',' << d.band << ',' << d.excluded << ',' << d.hit
            << ',' << d.face_id << ',' << d.alpha_deg << ',' << d.d_sil << ',' << d.d_cor << ',' << d.d_row << ',' << d.s << ',' << d.reason << '\n';}
        }
        for (const auto & d : icp.yaw_profile) {
          yaw_profile_dump << frame << ',' << d.offset_deg << ',' << d.cost << ',' << d.hits << ',' << d.misses << ',' << d.association_changes
            << ',' << d.face_ls_cost << ',' << d.brackets_off_cost
            << ',' << d.range_fixed_sigma_cost << ',' << d.range_propagated_cost << ',';
          for (const auto & transition : d.transitions) {
            yaw_profile_dump << transition[0] << ':' << transition[1] << '>' << transition[2] << ';';
          }
          yaw_profile_dump << '\n';
        }
        if (in_segment) {refined.us.push_back(icp.us);}
        if (in_segment) {
          face_ratios.push_back(icp.face_xy_ratio); silhouette_frames += icp.silhouette_active;
          ambiguous += icp.ambiguous; quadrant_conflicts += icp.quadrant_conflict;
        }
        if (icp.valid) {
          if (options.agent_quadrant_anchor && anchor_gap <= 10) {
            int turns = 0; bool rebased = false;
            icp.yaw = quad_anchor.apply(icp.yaw, &turns, &rebased);
            anchor_turned += turns != 0; anchor_rebased += rebased;
            if (rebased) {kf.reset();}
          }
          previous_yaw = icp.yaw; have_yaw = true;
          if (in_segment) {
          refined.x.push_back(icp.t.x()); refined.y.push_back(icp.t.y()); refined.z.push_back(icp.t.z());
          refined.yaw.push_back(icp.yaw); refined.stamps.push_back(stamp);
          roll.push_back(icp.roll * degrees); pitch.push_back(icp.pitch * degrees);
          offsets.push_back((icp.t.head<2>() - result.base_center.head<2>()).norm());
          }
        }
      }
      oc::PhotoResult photo;
      photo.reason = options.photo_params.enable ? "icp_invalid" : "disabled";
      double photo_us = 0, photo_cpu_us = 0;
      if (icp.valid && options.photo_params.enable) {
        timespec cpu_start{}, cpu_end{};
        clock_gettime(CLOCK_THREAD_CPUTIME_ID, &cpu_start);
        const auto start = std::chrono::steady_clock::now();
        photo = oc::estimatePhotoYaw(message, icp.t.x(), icp.t.y(), result.zbase,
          result.yaw_h + icp.k * M_PI_2, options.photo_params);
        photo_us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - start).count();
        clock_gettime(CLOCK_THREAD_CPUTIME_ID, &cpu_end);
        photo_cpu_us = (cpu_end.tv_sec - cpu_start.tv_sec) * 1e6 + (cpu_end.tv_nsec - cpu_start.tv_nsec) * 1e-3;
      }
      if (in_segment) {
        photo_valid += photo.valid; ++photo_reasons[photo.reason];
        if (icp.valid && options.photo_params.enable) {photo_runtime.push_back(photo_us);}
      }
      auto kf_params = options.kf_params;
      if (level.valid) {kf_params.accel_std = std::max(kf_params.accel_std, options.imu_level_kf_accel_std);}
      oc::StepBlockKfResult filtered;
      double kf_us = 0;
      if (kf_enabled) {
        const double dt = last_stamp == 0 ? .1 : (stamp - last_stamp) * 1e-9;
        const auto start = std::chrono::steady_clock::now();
        if (photo.valid && !icp.ambiguous) {
          auto observation = icp;
          observation.yaw = photo.yaw_rad;
          observation.cov.row(4).setZero(); observation.cov.col(4).setZero();
          observation.cov(4, 4) = std::pow(options.photo_params.yaw_sigma_deg / degrees, 2);
          filtered = kf.step(observation, dt, std::max(1e-6, result.zbase_span * result.zbase_span / 12), kf_params, level.valid ? imu_yaw_rate : std::numeric_limits<double>::quiet_NaN(), g_agent_yaw_rate);
        } else {
          filtered = kf.step(icp, dt, std::max(1e-6, result.zbase_span * result.zbase_span / 12), kf_params, level.valid ? imu_yaw_rate : std::numeric_limits<double>::quiet_NaN(), g_agent_yaw_rate);
        }
        kf_us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - start).count();
        kf_rows.push_back({frame, elapsed, kf_us, icp, filtered});
      }
      last_stamp = stamp;
      const double missing = std::numeric_limits<double>::quiet_NaN();
      if (csv.is_open()) {
        csv << frame << ',' << stamp << ',' << result.valid << ',' << result.verdict << ','
            << result.base_center.x() << ',' << result.base_center.y() << ',' << result.base_center.z()
            << ',' << result.yaw_h * degrees << ',' << result.zbase << ',' << result.zbase_pinned
            << ',' << result.zbase_from_lock << ',' << result.rms << ',' << result.lower_count
            << ',' << result.upper_count << ',' << result.timings.total_us
            << ',' << icp.valid << ',' << icp.ambiguous << ',' << icp.t.x() << ',' << icp.t.y() << ',' << icp.t.z()
            << ',' << icp.roll * degrees << ',' << icp.pitch * degrees << ',' << icp.yaw * degrees
            << ',' << icp.k << ',' << icp.n_hit << ',' << icp.n_miss << ',' << icp.n_edge
            << ',' << icp.rms_range_mm << ',' << icp.cost_margin << ',' << icp.rank << ',' << icp.us << ',' << icp.face_xy_ratio << ',' << icp.silhouette_active
            << ',' << std::sqrt(std::max(0.0, icp.cov(2, 2))) * degrees
            << ',' << std::sqrt(std::max(0.0, icp.cov(3, 3))) * degrees
            << ',' << icp.face_scale << ',' << icp.edge_scale
            << ',' << icp.face_chi2_dof << ',' << icp.edge_chi2_dof
            << ',' << icp.face_residual_std_mm << ',' << icp.range_residual_std_mm
            << ',' << icp.adjacent_miss_rows << ',' << icp.adjacent_background << ',' << icp.n_extent
            << ',' << icp.extent_scale << ',' << icp.extent_chi2_dof
            << ',' << icp.n_flagged << ',' << icp.n_rejected_flagged
            << ',' << elapsed << ',' << filtered.valid
            << ',' << (filtered.valid ? filtered.t.x() : missing)
            << ',' << (filtered.valid ? filtered.t.y() : missing)
            << ',' << (filtered.valid ? filtered.yaw * degrees : missing)
            << ',' << (filtered.valid ? filtered.vx : missing) << ',' << (filtered.valid ? filtered.vy : missing)
            << ',' << (filtered.valid ? filtered.omega * degrees : missing)
            << ',' << (filtered.valid ? std::sqrt(filtered.pose_cov(0, 0)) : missing)
            << ',' << (filtered.valid ? std::sqrt(filtered.pose_cov(1, 1)) : missing)
            << ',' << (filtered.valid ? std::sqrt(filtered.pose_cov(5, 5)) * degrees : missing)
            << ',' << filtered.rejected << ',' << filtered.frames_since_update
            << ',' << kf_us << ',' << filtered.motion_factor << ',' << filtered.stationary << ',' << filtered.huber_weight << ',' << icp.yaw_posterior_std_deg
            << ',' << icp.yaw_correlations[0] << ',' << icp.yaw_correlations[1]
            << ',' << icp.yaw_correlations[2] << ',' << icp.yaw_correlations[3]
            << ',' << icp.cov_legacy_yaw_std_deg << ',' << icp.cov_row_yaw_std_deg
            << ',' << icp.cov_col_yaw_std_deg << ',' << icp.cov_rows << ',' << icp.cov_cols;
        const auto & d = icp.diagnostics;
        csv << ',' << d.raw_roi << ',' << d.band1 << ',' << d.band2 << ',' << d.band4
            << ',' << d.band_excluded << ',' << d.rays << ',' << d.edge_only << ',' << d.range_miss
            << ',' << d.hit << ',' << d.pre_scale_k << ',' << d.post_scale_k << ',' << d.rescue_deg
            << ',' << d.max_abs_tilt_deg << ',' << d.support_tilt_deg << ',' << d.rejected_trials
            << ',' << d.margin << ',' << d.verdict << ',';
        for (const auto & h : d.hypotheses) {
          csv << h.pass << ':' << h.k << ':' << h.rescue_deg << ':' << h.initial_cost << ':'
              << h.initial_prior << ':' << h.final_cost << ':' << h.final_prior << ':'
              << h.roll_deg << ':' << h.pitch_deg << ':' << h.eligible << ';';
        }
        csv << ',' << icp.cost_best_k << ',' << icp.quadrant_conflict
            << ',' << photo.valid << ',' << photo.reason << ',' << photo.yaw_rad * degrees
            << ',' << photo.w1 << ',' << photo.w2 << ',' << photo.ratio
            << ',' << (!kf_enabled ? "disabled" : (!icp.valid || !filtered.valid || filtered.rejected ? "none" :
              (photo.valid && !icp.ambiguous ? "photo" : "icp")))
            << ',' << photo_us << ',' << photo_cpu_us
            << ',' << level.valid << ',' << (level.valid ? level.roll * degrees : 0)
            << ',' << (level.valid ? level.pitch * degrees : 0)
            << ',' << level.imu_roll * degrees << ',' << level.imu_pitch * degrees
            << ',' << level_us << ',' << level_cpu_us << ',' << imu_yaw_rate * degrees << '\n';
      }
      if (options.debug_gate_log) {std::cerr << "frame=" << frame << ' ' << result.candidate_verdicts << '\n';}
      if (options.timing_log) {std::cerr << "frame=" << frame << " us=" << result.timings.total_us << '\n';}
      if (result.valid) {prior = result; prior_age = 0; have_prior = true;}
    });
  for (auto * stream : {&edge_dump, &face_dump, &yaw_profile_dump}) {
    if (stream->is_open()) {
      stream->flush();
      if (!*stream) {throw std::runtime_error("failed writing diagnostic CSV");}
    }
  }
  if (csv.is_open()) {
    csv.flush();
    if (!csv) {throw std::runtime_error("failed writing CSV: " + options.csv);}
  }
  if (frames == 0) {throw std::runtime_error("no frames on topic: " + options.input_topic);}
  std::cout << "agent IMU frames=" << anchor_frames << " facing corrected=" << anchor_turned << " rebased=" << anchor_rebased << "\n";
  std::cout << "Level valid=" << level_valid << '/' << frames
            << " mean_us=" << moments(level_runtime).mean
            << " p95_us=" << oc::stepBlockPercentile(level_runtime, .95) << '\n';
  std::cout << "Photo valid=" << photo_valid << '/' << segment_frames
            << " ratio=" << (segment_frames ? static_cast<double>(photo_valid) / segment_frames : 0)
            << " mean_us=" << moments(photo_runtime).mean
            << " max_us=" << (photo_runtime.empty() ? 0 : *std::max_element(photo_runtime.begin(), photo_runtime.end())) << '\n';
  for (const auto & reason : photo_reasons) {std::cout << "photo_reason " << reason.first << '=' << reason.second << '\n';}
  std::cout << "Detector summary\n";
  measurements.print(segment_frames);
  if (icp_enabled) {
    std::cout << "ICP summary\n";
    std::cout << "silhouette_active=" << silhouette_frames << '/' << face_ratios.size()
              << " face_xy_ratio_p10/p50/p90=" << oc::stepBlockPercentile(face_ratios, .1) << '/'
              << oc::stepBlockPercentile(face_ratios, .5) << '/' << oc::stepBlockPercentile(face_ratios, .9) << '\n';
    refined.print(segment_frames, "ICP");
    std::cout << "ICP valid/detector=" << refined.x.size() << '/' << measurements.x.size()
              << " ambiguous=" << ambiguous << " median_xy_delta_mm=" << oc::stepBlockPercentile(offsets, .5) * 1000 << '\n';
    std::cout << "ICP quadrant_conflict_frames=" << quadrant_conflicts << '\n';
    for (const auto & item : {std::make_pair("roll", &roll), {"pitch", &pitch}}) {
      const auto stats = moments(*item.second);
      const auto count = std::min<std::size_t>(100, item.second->size());
      const std::vector<double> last(item.second->end() - count, item.second->end());
      std::cout << item.first << " mean_deg=" << stats.mean << " std_deg=" << stats.stddev
                << " last100_std_deg=" << moments(last).stddev << '\n';
    }
  }
  if (kf_enabled) {
    std::cout << "KF summary (std after 30 input frames per segment; sx/sy CSV units metres)\n";
    printKfSummary(kf_rows, options.segment_start, options.segment_end);
    if (options.bag.find("walk") != std::string::npos) {
      printKfSummary(kf_rows, 0, 30); printKfSummary(kf_rows, 30, 70); printKfSummary(kf_rows, 70, 100);
      printKfLag(kf_rows);
    }
  }
  return 0;
}
}  // namespace

int main(int argc, char ** argv)
{
  try {
    const auto options = arguments(argc, argv);
    if (options.help) {
      std::cout << "Usage: step_block_bag_eval <bag_dir> [--edge-mode N] [--param key=value ...] "
        "[--csv out.csv] [--edge-dump csv] [--face-dump csv] [--yaw-profile-dump csv --yaw-profile-frames 1,2] [--icp|--no-icp] [--model-stl path] [--kf|--no-kf] [--segment a:b]\n"
        "All detector parameters use the node defaults; repeated overrides apply in order.\n"
        "input_topic defaults to /ouster/points; stamp in the CSV is header time in nanoseconds.\n"
        "KF defaults on with ICP; --segment selects summaries, preserving all earlier filter history.\n"
        "Segment time is bag storage time from metadata start; KF dt is header-stamp time.\n"
        "Lag positive means KF delayed; turn end inferred by last 5-frame ICP yaw speed >5 deg/s in 30:70.\n"
        "No ROS node, DDS participant, or publisher is created.\n";
      return 0;
    }
    return evaluate(options);
  } catch (const std::exception & error) {
    std::cerr << "step_block_bag_eval: " << error.what() << '\n';
    return 1;
  }
}
