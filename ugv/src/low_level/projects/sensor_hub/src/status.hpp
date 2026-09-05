/*!
 * @file  status.hpp
 * @brief What the board reports about itself, independent of how it is sent.
 *
 * A plain struct and two enums. The transport — micro-ROS, publishing a
 * diagnostic_msgs/DiagnosticArray on /diagnostics — lives in ugv_uros, and
 * keeping the two apart means the answer to "what does the board know about
 * itself" can be read without also reading a serialiser.
 */
#ifndef UGV_SENSOR_HUB_STATUS_HPP
#define UGV_SENSOR_HUB_STATUS_HPP

#include <stdint.h>

#include "command.hpp"

namespace ugv {
namespace hub {

/*! How much of the estimate is real.
 *
 *  `kDegraded` is the one worth understanding: the position is still correct,
 *  but it steps once a second instead of flowing, and there is no heading at a
 *  standstill. A consumer deciding whether to drive autonomously should be told
 *  that in one field rather than having to infer it from a rate. */
enum class FilterState : uint8_t { kBoot, kWaitingGnss, kRunning, kDegraded };

const char* name_of(FilterState s);

struct StatusSnapshot
{
    double      imu_hz = 0.0;
    uint32_t    imu_bad = 0;
    double      gnss_hz = 0.0;
    uint8_t     gnss_quality = 0;
    FilterState filter = FilterState::kBoot;
    bool        estop = false;
    EstopSource estop_src = EstopSource::kNone;
    uint32_t    cmd_age_ms = 0;
    uint32_t    loop_max_ms = 0;
};

}  // namespace hub
}  // namespace ugv

#endif  // UGV_SENSOR_HUB_STATUS_HPP
