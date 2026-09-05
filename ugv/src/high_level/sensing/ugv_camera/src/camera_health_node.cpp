#include "ugv_camera/camera_health_node.hpp"

#include <algorithm>
#include <functional>

namespace ugv_camera
{

using diagnostic_msgs::msg::DiagnosticStatus;

namespace
{
//! Prime, so the stride never aligns with a row pitch and samples a fixed column.
constexpr size_t kStride = 97;
}  // namespace

uint64_t frame_hash(const std::vector<uint8_t> & data)
{
  // FNV-1a over the subsample. Not cryptographic and does not need to be — the
  // question is "did this frame change", not "is this frame correct".
  uint64_t h = 1469598103934665603ULL;
  for (size_t i = 0; i < data.size(); i += kStride) {
    h ^= data[i];
    h *= 1099511628211ULL;
  }
  return h;
}

double mean_intensity(const std::vector<uint8_t> & data)
{
  if (data.empty()) return 0.0;
  uint64_t sum = 0;
  size_t n = 0;
  for (size_t i = 0; i < data.size(); i += kStride) { sum += data[i]; ++n; }
  return n ? static_cast<double>(sum) / static_cast<double>(n) : 0.0;
}

double CameraState::hz(const rclcpp::Time & now, double window_s) const
{
  if (arrivals.size() < 2) return 0.0;
  if ((now - arrivals.back()).seconds() > window_s) return 0.0;
  const double span = (arrivals.back() - arrivals.front()).seconds();
  return span > 0.0 ? static_cast<double>(arrivals.size() - 1) / span : 0.0;
}

CameraHealthNode::CameraHealthNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("ugv_camera_health", options)
{
  min_hz_ = declare_parameter<double>("min_hz", 10.0);
  frozen_threshold_ = declare_parameter<int>("frozen_threshold", 10);
  dark_below_ = declare_parameter<double>("dark_below", 5.0);
  bright_above_ = declare_parameter<double>("bright_above", 250.0);
  window_s_ = declare_parameter<double>("window_s", 3.0);

  const auto names = declare_parameter<std::vector<std::string>>(
    "cameras", std::vector<std::string>{"front", "left", "right", "rear"});

  diag_ = std::make_unique<diagnostic_updater::Updater>(this);
  diag_->setHardwareID("arducam-imx900-x4");

  for (const auto & name : names) {
    CameraState st;
    st.name = name;
    st.topic = declare_parameter<std::string>(
      name + "_topic", "/ugv/cam/" + name + "/image_raw");

    // Best effort, depth 1: a health monitor that queues frames is measuring its
    // own queue, not the camera.
    st.sub = create_subscription<sensor_msgs::msg::Image>(
      st.topic, rclcpp::QoS(1).best_effort(),
      [this, name](const sensor_msgs::msg::Image::ConstSharedPtr msg) {
        on_image(name, msg);
      });

    cameras_[name] = std::move(st);

    // One diagnostic task per camera. "The cameras are fine" is not a useful
    // summary on a four-camera vehicle — the rear one having frozen is exactly
    // what you need to be told.
    diag_->add(
      "camera_" + name,
      [this, name](diagnostic_updater::DiagnosticStatusWrapper & s) {
        diagnose_one(name, s);
      });

    RCLCPP_INFO(get_logger(), "watching %s on %s", name.c_str(), cameras_[name].topic.c_str());
  }
}

void CameraHealthNode::on_image(
  const std::string & name, const sensor_msgs::msg::Image::ConstSharedPtr & msg)
{
  auto it = cameras_.find(name);
  if (it == cameras_.end()) return;
  CameraState & st = it->second;

  const auto now = this->now();
  st.arrivals.push_back(now);
  while (!st.arrivals.empty() && (now - st.arrivals.front()).seconds() > window_s_) {
    st.arrivals.pop_front();
  }
  st.last_arrival = now;
  ++st.frames;

  st.width = msg->width;
  st.height = msg->height;
  st.encoding = msg->encoding;
  st.frame_id = msg->header.frame_id;

  const uint64_t h = frame_hash(msg->data);
  if (st.frames > 1 && h == st.last_hash) {
    ++st.consecutive_identical;
    if (st.consecutive_identical == static_cast<uint32_t>(frozen_threshold_)) {
      ++st.frozen_runs;
      RCLCPP_ERROR(
        get_logger(),
        "camera '%s' is FROZEN: %d byte-identical frames. The topic is still "
        "publishing at its normal rate — anything consuming it sees a stationary "
        "world and believes it. Re-plug the camera or reset the USB bus.",
        name.c_str(), frozen_threshold_);
    }
  } else {
    if (st.consecutive_identical >= static_cast<uint32_t>(frozen_threshold_)) {
      RCLCPP_INFO(get_logger(), "camera '%s' is producing new frames again", name.c_str());
    }
    st.consecutive_identical = 0;
  }
  st.last_hash = h;

  st.mean_intensity = mean_intensity(msg->data);
}

void CameraHealthNode::diagnose_one(
  const std::string & name, diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  auto it = cameras_.find(name);
  if (it == cameras_.end()) {
    stat.summary(DiagnosticStatus::ERROR, "unknown camera");
    return;
  }
  const CameraState & st = it->second;
  const auto now = this->now();
  const double hz = st.hz(now, window_s_);

  stat.add("topic", st.topic);
  stat.add("frame_id", st.frame_id);
  stat.add("hz", hz);
  stat.add("frames", static_cast<int>(st.frames));
  stat.add("resolution", std::to_string(st.width) + "x" + std::to_string(st.height));
  stat.add("encoding", st.encoding);
  stat.add("mean_intensity", st.mean_intensity);
  stat.add("frozen_runs", static_cast<int>(st.frozen_runs));

  if (st.frames == 0) {
    stat.summary(
      DiagnosticStatus::ERROR,
      "no frames. Is the driver running, and is the device present? "
      "./scripts/run/camera.sh --list");
    return;
  }
  if ((now - st.last_arrival).seconds() > 2.0) {
    stat.summary(DiagnosticStatus::ERROR, "stopped publishing");
    return;
  }
  if (st.consecutive_identical >= static_cast<uint32_t>(frozen_threshold_)) {
    stat.summaryf(
      DiagnosticStatus::ERROR, "FROZEN — %u identical frames, still publishing at %.1f Hz",
      st.consecutive_identical, hz);
    return;
  }
  if (st.mean_intensity < dark_below_) {
    stat.summaryf(
      DiagnosticStatus::WARN, "black (mean %.1f) — lens cap, or exposure collapsed",
      st.mean_intensity);
    return;
  }
  if (st.mean_intensity > bright_above_) {
    stat.summaryf(
      DiagnosticStatus::WARN, "saturated (mean %.1f) — exposure or a light in frame",
      st.mean_intensity);
    return;
  }
  if (hz < min_hz_) {
    stat.summaryf(DiagnosticStatus::WARN, "%.1f Hz, expected >= %.1f", hz, min_hz_);
    return;
  }

  stat.summaryf(
    DiagnosticStatus::OK, "%.1f Hz, %ux%u %s", hz, st.width, st.height, st.encoding.c_str());
}

}  // namespace ugv_camera

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(ugv_camera::CameraHealthNode)
