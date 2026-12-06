// Thins the full Ouster cloud (2048x128, ~12.6 MB per frame) into a few thousand points at a
// low rate so the surroundings can be shown in a browser over Wi-Fi.
//
// Method: take every col_stride-th column and row_stride-th ring, keep points inside the range
// and height window, then keep one point per voxel. Output is x, y, z, intensity (float32),
// where intensity is the Ouster reflectivity (0..255) when the cloud has that field.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>
#include <unordered_set>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

namespace
{
struct FieldRef
{
  int offset = -1;
  uint8_t datatype = 0;
};

FieldRef findField(const sensor_msgs::msg::PointCloud2 & msg, const std::string & name)
{
  for (const auto & f : msg.fields) {
    if (f.name == name) {return {static_cast<int>(f.offset), f.datatype};}
  }
  return {};
}

float readScalar(const uint8_t * p, uint8_t datatype)
{
  using sensor_msgs::msg::PointField;
  switch (datatype) {
    case PointField::FLOAT32: {float v; std::memcpy(&v, p, 4); return v;}
    case PointField::UINT16: {uint16_t v; std::memcpy(&v, p, 2); return v;}
    case PointField::UINT8: return *p;
    case PointField::UINT32: {uint32_t v; std::memcpy(&v, p, 4); return static_cast<float>(v);}
    default: return 0.f;
  }
}
}  // namespace

class CloudOverviewNode : public rclcpp::Node
{
public:
  CloudOverviewNode()
  : Node("cloud_overview_node")
  {
    input_topic_ = declare_parameter<std::string>("input_topic", "/ouster/points");
    output_topic_ = declare_parameter<std::string>("output_topic", "/ouster/overview");
    rate_hz_ = declare_parameter<double>("rate_hz", 2.0);
    col_stride_ = std::max<int64_t>(1, declare_parameter<int64_t>("col_stride", 4));
    row_stride_ = std::max<int64_t>(1, declare_parameter<int64_t>("row_stride", 2));
    voxel_ = declare_parameter<double>("voxel", 0.20);          // [m]
    min_range_ = declare_parameter<double>("min_range", 0.3);   // [m] drops the robot's own body
    max_range_ = declare_parameter<double>("max_range", 30.0);  // [m]
    z_min_ = declare_parameter<double>("z_min", -5.0);          // [m] in the lidar frame
    z_max_ = declare_parameter<double>("z_max", 5.0);
    max_points_ = std::max<int64_t>(100, declare_parameter<int64_t>("max_points", 8000));

    pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(output_topic_, rclcpp::SensorDataQoS());
    // Depth 1: only the newest frame matters, older ones would just queue up 12 MB each.
    sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      input_topic_, rclcpp::SensorDataQoS().keep_last(1),
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {onCloud(*msg);});
    RCLCPP_INFO(get_logger(), "overview: %s -> %s at %.1f Hz, voxel %.2f m, range %.1f..%.1f m",
      input_topic_.c_str(), output_topic_.c_str(), rate_hz_, voxel_, min_range_, max_range_);
  }

private:
  void onCloud(const sensor_msgs::msg::PointCloud2 & msg)
  {
    const auto now = std::chrono::steady_clock::now();
    if (rate_hz_ > 0 && std::chrono::duration<double>(now - last_out_).count() < 0.95 / rate_hz_) {return;}

    const FieldRef fx = findField(msg, "x"), fy = findField(msg, "y"), fz = findField(msg, "z");
    using sensor_msgs::msg::PointField;
    if (fx.offset < 0 || fy.offset < 0 || fz.offset < 0 || fx.datatype != PointField::FLOAT32 ||
      fy.datatype != PointField::FLOAT32 || fz.datatype != PointField::FLOAT32)
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "input cloud has no float32 x/y/z fields");
      return;
    }
    FieldRef fi = findField(msg, "reflectivity");
    if (fi.offset < 0) {fi = findField(msg, "intensity");}
    last_out_ = now;

    const size_t width = msg.width, height = msg.height, step = msg.point_step;
    if (width == 0 || height == 0 || msg.data.size() < static_cast<size_t>(msg.row_step) * height) {return;}
    // An unorganized cloud (height 1) has no rings: thin it by the product of both strides instead.
    const size_t cs = height > 1 ? col_stride_ : col_stride_ * row_stride_;
    const size_t rs = height > 1 ? row_stride_ : 1;

    const float inv_voxel = voxel_ > 0 ? static_cast<float>(1.0 / voxel_) : 0.f;
    const float r2_min = static_cast<float>(min_range_ * min_range_), r2_max = static_cast<float>(max_range_ * max_range_);
    kept_.clear(); seen_.clear();
    for (size_t row = 0; row < height; row += rs) {
      const uint8_t * line = msg.data.data() + row * msg.row_step;
      for (size_t col = 0; col < width; col += cs) {
        const uint8_t * p = line + col * step;
        float x, y, z;
        std::memcpy(&x, p + fx.offset, 4); std::memcpy(&y, p + fy.offset, 4); std::memcpy(&z, p + fz.offset, 4);
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {continue;}
        const float r2 = x * x + y * y + z * z;
        if (r2 < r2_min || r2 > r2_max || z < z_min_ || z > z_max_) {continue;}
        if (inv_voxel > 0) {
          // 21 bits per axis: +-1e6 voxels, far beyond any range the sensor reaches.
          const auto q = [inv_voxel](float v) {
              return static_cast<uint64_t>(static_cast<int64_t>(std::floor(v * inv_voxel)) + (1 << 20)) & 0x1FFFFF;
            };
          if (!seen_.insert((q(x) << 42) | (q(y) << 21) | q(z)).second) {continue;}
        }
        kept_.push_back({x, y, z, fi.offset >= 0 ? readScalar(p + fi.offset, fi.datatype) : 0.f});
      }
    }
    // Too many survivors: keep an even spread instead of the first max_points (which would be
    // only the lowest rings).
    const size_t keep_every = (kept_.size() + max_points_ - 1) / max_points_;

    sensor_msgs::msg::PointCloud2 out;
    out.header = msg.header;
    out.height = 1;
    out.is_bigendian = false; out.is_dense = true;
    out.point_step = 16;
    const char * names[4] = {"x", "y", "z", "intensity"};
    for (int i = 0; i < 4; ++i) {
      PointField f; f.name = names[i]; f.offset = 4 * i; f.datatype = PointField::FLOAT32; f.count = 1;
      out.fields.push_back(f);
    }
    out.data.reserve(kept_.size() / std::max<size_t>(1, keep_every) * 16 + 16);
    for (size_t i = 0; i < kept_.size(); i += std::max<size_t>(1, keep_every)) {
      const uint8_t * b = reinterpret_cast<const uint8_t *>(&kept_[i]);
      out.data.insert(out.data.end(), b, b + 16);
    }
    out.width = out.data.size() / 16;
    out.row_step = out.data.size();
    pub_->publish(out);
  }

  struct Pt {float x, y, z, i;};
  std::string input_topic_, output_topic_;
  double rate_hz_, voxel_, min_range_, max_range_, z_min_, z_max_;
  int64_t col_stride_, row_stride_, max_points_;
  std::chrono::steady_clock::time_point last_out_{};
  std::vector<Pt> kept_;
  std::unordered_set<uint64_t> seen_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CloudOverviewNode>());
  rclcpp::shutdown();
  return 0;
}
