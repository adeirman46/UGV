#include "ugv_lidar/lidar_health_node.hpp"

#include <algorithm>
#include <cmath>

namespace ugv_lidar
{

using diagnostic_msgs::msg::DiagnosticStatus;

/* ── RateWindow ────────────────────────────────────────────────────────────── */

void RateWindow::tick(const rclcpp::Time & now)
{
  stamps_.push_back(now);
  while (!stamps_.empty() && (now - stamps_.front()).seconds() > window_s_) {
    stamps_.pop_front();
  }
}

double RateWindow::hz(const rclcpp::Time & now) const
{
  if (stamps_.size() < 2) return 0.0;
  // Nothing for longer than the window: report zero rather than the rate this
  // sensor used to have.
  if ((now - stamps_.back()).seconds() > window_s_) return 0.0;

  const double span = (stamps_.back() - stamps_.front()).seconds();
  if (span <= 0.0) return 0.0;
  return static_cast<double>(stamps_.size() - 1) / span;
}

/* ── Node ──────────────────────────────────────────────────────────────────── */

LidarHealthNode::LidarHealthNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("ugv_lidar_health", options)
{
  min_cloud_hz_ = declare_parameter<double>("min_cloud_hz", 8.0);
  min_imu_hz_ = declare_parameter<double>("min_imu_hz", 150.0);
  min_points_per_s_ = declare_parameter<double>("min_points_per_s", 100000.0);
  max_clock_offset_s_ = declare_parameter<double>("max_clock_offset_s", 0.1);

  sub_cloud_ = create_subscription<sensor_msgs::msg::PointCloud2>(
    "points", rclcpp::SensorDataQoS(),
    std::bind(&LidarHealthNode::on_cloud, this, std::placeholders::_1));

  sub_imu_ = create_subscription<sensor_msgs::msg::Imu>(
    "imu", rclcpp::SensorDataQoS(),
    std::bind(&LidarHealthNode::on_imu, this, std::placeholders::_1));

  diag_ = std::make_unique<diagnostic_updater::Updater>(this);
  diag_->setHardwareID("livox-mid360");
  diag_->add("lidar", this, &LidarHealthNode::diagnose);

  window_start_ = this->now();

  RCLCPP_INFO(
    get_logger(),
    "watching 'points' and 'imu'; expecting >= %.1f Hz, >= %.0f points/s, IMU >= %.0f Hz",
    min_cloud_hz_, min_points_per_s_, min_imu_hz_);
}

void LidarHealthNode::on_cloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  const auto now = this->now();
  cloud_rate_.tick(now);
  ++clouds_;
  frame_id_ = msg->header.frame_id;

  const uint64_t n = static_cast<uint64_t>(msg->width) * msg->height;
  if (n == 0) {
    ++empty_clouds_;
    ++consecutive_empty_;
  } else {
    consecutive_empty_ = 0;
    points_ += n;
    window_points_ += n;
  }

  // Points per second over a 1 s window. Counting points rather than messages
  // is what separates "the sensor is slow" from "the sensor is returning
  // nothing" — both give a plausible cloud at a plausible rate.
  const double span = (now - window_start_).seconds();
  if (span >= 1.0) {
    last_points_per_s_ = static_cast<double>(window_points_) / span;
    window_points_ = 0;
    window_start_ = now;
  }

  // The sensor stamps from its own clock. A large, stable offset means it is not
  // synchronised to the host — and LiDAR-inertial odometry, which needs the IMU
  // and the scan aligned to microseconds, is then integrating two different
  // timelines. It still runs. It just produces a map that is subtly wrong.
  if (msg->header.stamp.sec != 0) {
    const double offset = (now - rclcpp::Time(msg->header.stamp)).seconds();
    // Low-pass, because a single late message is scheduling, not a clock error.
    clock_offset_s_ = have_offset_ ? (0.95 * clock_offset_s_ + 0.05 * offset) : offset;
    have_offset_ = true;
  }
}

void LidarHealthNode::on_imu(const sensor_msgs::msg::Imu::SharedPtr)
{
  imu_rate_.tick(this->now());
}

void LidarHealthNode::diagnose(diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  const auto now = this->now();
  const double chz = cloud_rate_.hz(now);
  const double ihz = imu_rate_.hz(now);

  stat.add("frame_id", frame_id_.empty() ? "(none yet)" : frame_id_);
  stat.add("cloud_hz", chz);
  stat.add("points_per_s", last_points_per_s_);
  stat.add("imu_hz", ihz);
  stat.add("clouds", static_cast<int>(clouds_));
  stat.add("empty_clouds", static_cast<int>(empty_clouds_));
  stat.add("clock_offset_s", clock_offset_s_);

  if (clouds_ == 0) {
    stat.summary(
      DiagnosticStatus::ERROR,
      "no point cloud at all. Is the driver running, and is the host on the "
      "sensor's subnet? ./scripts/run/module/lidar.sh --check");
    return;
  }
  if (chz < min_cloud_hz_ * 0.5) {
    stat.summaryf(DiagnosticStatus::ERROR, "cloud rate %.1f Hz — the sensor has stopped", chz);
    return;
  }
  if (consecutive_empty_ > 5) {
    stat.summaryf(
      DiagnosticStatus::ERROR, "%lu consecutive empty clouds — the sensor sees nothing",
      static_cast<unsigned long>(consecutive_empty_));
    return;
  }
  if (last_points_per_s_ > 0.0 && last_points_per_s_ < min_points_per_s_) {
    stat.summaryf(
      DiagnosticStatus::WARN,
      "%.0f points/s, expected >= %.0f. A sparse cloud still maps — badly.",
      last_points_per_s_, min_points_per_s_);
    return;
  }
  if (ihz < min_imu_hz_) {
    stat.summaryf(
      DiagnosticStatus::WARN,
      "LiDAR IMU at %.0f Hz, expected >= %.0f. LiDAR-inertial odometry will "
      "degrade to LiDAR-only without saying so.",
      ihz, min_imu_hz_);
    return;
  }
  if (have_offset_ && std::fabs(clock_offset_s_) > max_clock_offset_s_) {
    stat.summaryf(
      DiagnosticStatus::WARN,
      "sensor clock is %.3f s from the host's. Enable PTP, or LIO is aligning "
      "two different timelines.",
      clock_offset_s_);
    return;
  }
  if (chz < min_cloud_hz_) {
    stat.summaryf(DiagnosticStatus::WARN, "cloud rate %.1f Hz, expected >= %.1f", chz, min_cloud_hz_);
    return;
  }

  stat.summaryf(
    DiagnosticStatus::OK, "%.1f Hz, %.0fk points/s, IMU %.0f Hz",
    chz, last_points_per_s_ / 1000.0, ihz);
}

}  // namespace ugv_lidar

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(ugv_lidar::LidarHealthNode)
