/*!
 * @file  camera_health_node.hpp
 * @brief "Are the cameras actually working?" — for all four at once.
 *
 * A USB camera fails in three ways that a launch file cannot distinguish, and
 * that rviz makes look fine:
 *
 *   1. IT STOPS PUBLISHING. Obvious, and the easiest of the three.
 *
 *   2. IT PUBLISHES THE SAME FRAME FOR EVER. The driver keeps its timer, the
 *      topic keeps its rate, rviz keeps showing an image — and the image has
 *      not changed since the bus glitched. This is the one that costs a day: a
 *      detector sees a stationary world and reports it confidently, and nothing
 *      anywhere says the sensor is dead. Detected here by hashing the frame and
 *      counting consecutive identical hashes.
 *
 *   3. IT PUBLISHES BLACK, OR WHITE. Auto-exposure lost, lens cap on, sensor in
 *      an error state. The mean intensity says so in one number.
 *
 * All three are per-camera, and reported per-camera, because on a four-camera
 * vehicle "the cameras are fine" is not a useful summary — the rear one having
 * frozen is exactly what you need to be told.
 */
#ifndef UGV_CAMERA_HEALTH_NODE_HPP
#define UGV_CAMERA_HEALTH_NODE_HPP

#include <deque>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <diagnostic_updater/diagnostic_updater.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace ugv_camera
{

//! Per-camera state. One of these for each of the four.
struct CameraState
{
  std::string name;
  std::string topic;
  std::string frame_id;

  std::deque<rclcpp::Time> arrivals;
  rclcpp::Time last_arrival{0, 0, RCL_ROS_TIME};

  uint64_t frames = 0;
  uint64_t frozen_runs = 0;         //!< how many times it has frozen
  uint32_t consecutive_identical = 0;
  uint64_t last_hash = 0;

  double mean_intensity = 0.0;      //!< 0 = black, 255 = white
  uint32_t width = 0, height = 0;
  std::string encoding;

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub;

  double hz(const rclcpp::Time & now, double window_s) const;
};

class CameraHealthNode : public rclcpp::Node
{
public:
  explicit CameraHealthNode(const rclcpp::NodeOptions & options);

private:
  void on_image(const std::string & name, const sensor_msgs::msg::Image::ConstSharedPtr & msg);
  void diagnose_one(const std::string & name, diagnostic_updater::DiagnosticStatusWrapper & stat);

  double min_hz_ = 10.0;
  //! A run this long of byte-identical frames is a frozen camera. Ten frames is
  //! under a second at 15 Hz — long enough that a genuinely static scene in
  //! front of a noiseless sensor does not trip it, short enough to catch the
  //! fault before it matters.
  int frozen_threshold_ = 10;
  double dark_below_ = 5.0;
  double bright_above_ = 250.0;
  double window_s_ = 3.0;

  std::map<std::string, CameraState> cameras_;
  std::unique_ptr<diagnostic_updater::Updater> diag_;
};

/*! A cheap content hash, over a SUBSAMPLE of the image.
 *
 *  Hashing every byte of four 2.3 MP frames fifteen times a second is real CPU
 *  on a Xavier for a diagnostic. Every 97th byte — a prime, so the stride never
 *  aligns with the row pitch and lands on a fixed column — is enough to catch a
 *  frozen sensor and costs nothing. It is not a checksum and does not need to
 *  be: the question is "did this frame change", not "is this frame correct". */
uint64_t frame_hash(const std::vector<uint8_t> & data);

//! Mean byte value, on the same subsample. Black and white are single numbers.
double mean_intensity(const std::vector<uint8_t> & data);

}  // namespace ugv_camera

#endif  // UGV_CAMERA_HEALTH_NODE_HPP
