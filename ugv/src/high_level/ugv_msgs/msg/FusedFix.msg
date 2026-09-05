# The low-level board's own fused solution: GNSS anchored, IMU interpolated.
#
# Published ALONGSIDE nav_msgs/Odometry rather than instead of it. Odometry is
# what the ROS stack consumes; this keeps the geodetic form and, more usefully,
# `position_sigma_m` — the filter's own estimate of how wrong it is, which is
# what lets a consumer tell a 30 cm solution from a 30 m one without knowing
# anything about GNSS. It grows visibly while the receiver is out and the
# solution is pure dead reckoning.

std_msgs/Header header

float64 latitude              # degrees, + north
float64 longitude             # degrees, + east
float32 speed_mps
float32 heading_deg           # CW from TRUE north — map convention, not REP-103.
                              # The bridge also publishes a REP-103 yaw in the
                              # Odometry message; converting in exactly one place
                              # is the point of having both.
float32 position_sigma_m      # 1-sigma horizontal, from the filter's covariance
uint8   gnss_quality          # the quality digit behind the solution
float32 imu_hz                # 0.0 = GNSS-only, see McuStatus
float32 yaw_rate_bias_dps     # a bias that settles and stays is a healthy gyro;
                              # one that keeps climbing means the heading is
                              # being corrected against something the gyro
                              # disagrees with — check the mounting sign first
