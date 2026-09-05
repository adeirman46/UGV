/*!
 * @file  lidar_health_node.hpp
 * @brief "Is the LiDAR actually working?" — answered without opening rviz.
 *
 * A Livox MID-360 fails in ways that all look the same from a launch file: it
 * publishes an empty cloud, or a cloud at a tenth of the rate, or a cloud whose
 * timestamps are minutes away from the host's. In every case the driver reports
 * success and rviz shows *something*, and the fault is discovered two layers up
 * as "the mapping is bad".
 *
 * So each of those is measured here and reported through /diagnostics, where the
 * whole vehicle's health is already collected.
 *
 * ── What is checked, and why each one ────────────────────────────────────────
 *
 *   point rate      A MID-360 emits ~200 000 points/s. A tenth of that is a
 *                   sensor that is spinning up, overheating, or on a link that
 *                   is dropping packets — all of which produce a *plausible*
 *                   sparse cloud that SLAM will happily consume and mis-align.
 *
 *   empty clouds    A message with width 0 is the driver saying "nothing came
 *                   back this cycle". One is noise; a run of them is a sensor
 *                   that has stopped seeing.
 *
 *   IMU rate        The MID-360's internal IMU runs at ~200 Hz and is what
 *                   LiDAR-inertial odometry integrates. If it stops, LIO
 *                   silently degrades to LiDAR-only — which still runs, and
 *                   still produces a map, and is much worse.
 *
 *   clock offset    The sensor timestamps from its own clock. If PTP is not
 *                   running the offset is arbitrary, and LIO's IMU-to-scan
 *                   alignment — which needs microseconds — is meaningless. This
 *                   is the single most common reason a working sensor produces
 *                   an unusable map.
 */
#ifndef UGV_LIDAR_HEALTH_NODE_HPP
#define UGV_LIDAR_HEALTH_NODE_HPP

#include <deque>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include <diagnostic_updater/diagnostic_updater.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace ugv_lidar
{

/*! Rate over a sliding window of arrival times.
 *
 *  A window rather than an exponential average because the question asked of it
 *  — "is this sensor delivering what it claims?" — needs a number that is honest
 *  about a gap. An EWMA smooths a two-second dropout into a slightly low rate;
 *  a window shows it. */
class RateWindow
{
public:
  explicit RateWindow(double window_s = 2.0) : window_s_(window_s) {}

  void tick(const rclcpp::Time & now);
  //! 0.0 when nothing has arrived for longer than the window — a dead sensor
  //! reads zero rather than holding its last healthy rate for ever.
  double hz(const rclcpp::Time & now) const;

private:
  double window_s_;
  std::deque<rclcpp::Time> stamps_;
};

class LidarHealthNode : public rclcpp::Node
{
public:
  explicit LidarHealthNode(const rclcpp::NodeOptions & options);

private:
  void on_cloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
  void on_imu(const sensor_msgs::msg::Imu::SharedPtr msg);
  void diagnose(diagnostic_updater::DiagnosticStatusWrapper & stat);

  // Expectations, as parameters rather than constants: a MID-360 in a different
  // scan mode has a different point rate, and a threshold that cannot be moved
  // is a threshold someone will disable entirely.
  double min_cloud_hz_ = 8.0;
  double min_imu_hz_ = 150.0;
  double min_points_per_s_ = 100000.0;
  double max_clock_offset_s_ = 0.1;

  RateWindow cloud_rate_{2.0};
  RateWindow imu_rate_{2.0};

  uint64_t clouds_ = 0;
  uint64_t empty_clouds_ = 0;
  uint64_t consecutive_empty_ = 0;
  uint64_t points_ = 0;
  double last_points_per_s_ = 0.0;
  double clock_offset_s_ = 0.0;
  bool have_offset_ = false;
  std::string frame_id_;

  rclcpp::Time window_start_{0, 0, RCL_ROS_TIME};
  uint64_t window_points_ = 0;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_cloud_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
  std::unique_ptr<diagnostic_updater::Updater> diag_;
};

}  // namespace ugv_lidar

#endif  // UGV_LIDAR_HEALTH_NODE_HPP
