#include "command.hpp"

#include "config.hpp"

#include <string.h>

namespace ugv {
namespace hub {


namespace {

/*! Hard ceilings, applied after parsing and before anything acts on the value.
 *
 *  These are not tuning. They are the last line between a host bug — a unit
 *  confusion, an uninitialised variable, a controller that diverged — and a
 *  vehicle accelerating to whatever number happened to be in memory. A command
 *  outside them is rejected rather than clamped: clamping would let a wildly
 *  wrong command drive the vehicle at the limit while reporting success, which
 *  is the worst of both. The vehicle's real limits belong in the ROS 2
 *  configuration; these only have to be low enough to be survivable.
 */
const double kMaxSpeedMps  = 5.0;
const double kMaxYawRateRps = 3.0;


}  // namespace

const char* name_of(Mode m)
{
    switch (m) {
        case Mode::kIdle:   return "idle";
        case Mode::kManual: return "manual";
        case Mode::kAuto:   return "auto";
        case Mode::kHold:   return "hold";
        default:            return "unknown";
    }
}



bool CommandHandler::accept_velocity(double v_mps, double omega_rps, uint32_t stamp_ms)
{
    // The identical limits handle_cmd() applies. Written once, here, and called
    // from both — a second copy is a second thing to raise when the vehicle gets
    // faster, and the copy that is missed is a limit that silently is not one.
    if (v_mps > kMaxSpeedMps || v_mps < -kMaxSpeedMps ||
        omega_rps > kMaxYawRateRps || omega_rps < -kMaxYawRateRps) {
        ++rejected_;
        return false;
    }
    if (estop_) {
        ++rejected_;
        return false;
    }

    mode_        = Mode::kAuto;   // a command from ROS 2 is an autonomous one
    v_mps_       = v_mps;
    omega_rps_   = omega_rps;
    last_cmd_ms_ = stamp_ms;
    ever_cmd_    = true;
    ++accepted_;
    return true;
}




void CommandHandler::tick()
{
    if (estop_ || !ever_cmd_) return;

    // Rule 1. Fires on silence, which delivers no bytes — hence a tick rather
    // than a check inside service().
    if (millis() - last_cmd_ms_ > UGV_CMD_TIMEOUT_MS) {
        estop_     = true;
        estop_src_ = EstopSource::kLinkTimeout;
        mode_      = Mode::kIdle;
        v_mps_ = omega_rps_ = 0.0;
        // A FLAG, not a publish. This class must stay transport-free: it is the
        // safety layer, and the three rules at the top of command.hpp should be
        // reviewable without also reading a message serialiser. The caller polls
        // this and puts it on /ugv/events.
        timeout_event_ = true;
    }
}

Setpoint CommandHandler::setpoint() const
{
    Setpoint s;
    if (estop_ || !ever_cmd_) return s;                 // zero, live = false
    if (millis() - last_cmd_ms_ > UGV_CMD_TIMEOUT_MS) return s;
    if (mode_ == Mode::kIdle || mode_ == Mode::kHold) { s.mode = mode_; return s; }

    s.mode      = mode_;
    s.v_mps     = v_mps_;
    s.omega_rps = omega_rps_;
    s.live      = true;
    return s;
}

uint32_t CommandHandler::cmd_age_ms() const
{
    if (!ever_cmd_) return 0xFFFFFFFFu;   // never, which is not "a long time ago"
    return millis() - last_cmd_ms_;
}

bool host_may_release(EstopSource s)
{
    return s == EstopSource::kHost || s == EstopSource::kLinkTimeout;
}

void CommandHandler::assert_estop(EstopSource src, const char* why)
{
    (void)why;                            // reported through /diagnostics now
    if (estop_) return;                   // the FIRST cause is the useful one
    estop_     = true;
    estop_src_ = src;
    mode_      = Mode::kIdle;
    v_mps_ = omega_rps_ = 0.0;
}

void CommandHandler::release_estop()
{
    // The latch clears; the SETPOINT does not come back. `ever_cmd_` is left as
    // it is and `last_cmd_ms_` is not refreshed, so the vehicle stays stopped
    // until a fresh command arrives. A release that resumed the interrupted
    // motion would make the e-stop a pause button.
    estop_     = false;
    estop_src_ = EstopSource::kNone;
    mode_      = Mode::kIdle;
    v_mps_ = omega_rps_ = 0.0;
}

bool CommandHandler::take_timeout_event()
{
    const bool e = timeout_event_;
    timeout_event_ = false;
    return e;
}

const char* name_of(EstopSource s)
{
    switch (s) {
        case EstopSource::kNone:        return "none";
        case EstopSource::kHost:        return "host";
        case EstopSource::kRc:          return "rc";
        case EstopSource::kLinkTimeout: return "link-timeout";
        case EstopSource::kMcu:         return "mcu";
        default:                        return "unknown";
    }
}

}  // namespace hub
}  // namespace ugv
