/*!
 * @file  command.hpp
 * @brief The host command path, and the safety rules that sit on top of it.
 *
 * Kept apart from the sensor path for a reason that is not tidiness: the sensor
 * path may fail without stopping the vehicle, and this one may not. A GNSS
 * receiver that goes quiet degrades the position estimate. A command path that
 * goes quiet leaves a moving vehicle with no supervisor, and the only correct
 * response is to stop. Reviewing that rule should not require reading a
 * scheduler.
 *
 * Three rules, and each exists because of a specific failure:
 *
 *   1. NO COMMAND, NO MOTION. A command older than UGV_CMD_TIMEOUT_MS brakes to
 *      zero and latches `link-timeout`. A host that crashes, a USB cable that
 *      falls out, and a container being rebuilt all look identical from here,
 *      and all three must stop the vehicle rather than let the last commanded
 *      velocity continue forever.
 *
 *   2. E-STOP DOES NOT SELF-CLEAR. Releasing it takes an explicit `false` on
 *      /ugv/estop. A stop that clears when its cause clears re-arms a vehicle
 *      nobody is standing next to.
 *
 *   3. AN OUT-OF-RANGE COMMAND IS NOT A COMMAND. It is counted as rejected and
 *      does not refresh the timeout. Otherwise a publisher emitting nonsense at
 *      50 Hz would keep the vehicle alive while commanding nothing coherent.
 *
 * Commands arrive over micro-ROS as geometry_msgs/Twist on /cmd_vel. This class
 * never touches a serial port — it is the safety layer, and keeping the
 * transport out of it is what makes the three rules above reviewable on their
 * own.
 */
#ifndef UGV_SENSOR_HUB_COMMAND_HPP
#define UGV_SENSOR_HUB_COMMAND_HPP

#include <Arduino.h>

#include <stdint.h>

namespace ugv {
namespace hub {

enum class Mode : uint8_t { kIdle, kManual, kAuto, kHold };

const char* name_of(Mode m);

/*! The setpoint the motion controller should act on RIGHT NOW.
 *  Already has the safety rules applied — a caller that uses this cannot forget
 *  to check the e-stop, because a stopped vehicle's setpoint is zero here. */
struct Setpoint
{
    Mode   mode = Mode::kIdle;
    double v_mps = 0.0;        //!< + forward
    double omega_rps = 0.0;    //!< + LEFT (REP-103), unlike heading which is + CW
    bool   live = false;       //!< false when stopped, timed out or idle
};

//! Who asserted the e-stop. Reported in /diagnostics so "why will it not move"
//! has an answer without a debugger.
enum class EstopSource : uint8_t { kNone, kHost, kRc, kLinkTimeout, kMcu };

const char* name_of(EstopSource s);

/*! Whether an e-stop from this source may be cleared from the host.
 *
 *  kHost and kLinkTimeout are the operator's own to clear: they asserted it
 *  themselves, or the link they command over dropped and has visibly come back
 *  — the release message is itself the evidence that it did.
 *
 *  kMcu is a fault this board found in itself and kRc is a physical switch
 *  someone pressed. Clearing either from a tablet several kilometres away would
 *  be silencing an alarm without seeing what set it off, so neither is
 *  releasable over the link. Those need a human at the vehicle. */
bool host_may_release(EstopSource s);

class CommandHandler
{
public:
    CommandHandler() = default;

    //! Applies rule 1. Call every loop, even when nothing arrived — the timeout
    //! must fire on SILENCE, which by definition delivers no bytes to trigger it.
    void tick();

    Setpoint setpoint() const;

    bool        estopped() const   { return estop_; }
    EstopSource estop_source() const { return estop_src_; }
    uint32_t    cmd_age_ms() const;

    //! Asserted by the MCU itself — a sensor fault, an over-current, anything
    //! this board discovers on its own. Latches like any other e-stop.
    void assert_estop(EstopSource src, const char* why);

    /*! A velocity setpoint, from /cmd_vel.
     *
     *  The ONLY way a command enters. Limits, the e-stop latch and the timestamp
     *  the 300 ms timeout measures from are all applied here, so there is one
     *  place to review and no second path that could behave differently.
     *
     *  @return false if refused — over a limit, or the e-stop is latched. */
    bool accept_velocity(double v_mps, double omega_rps, uint32_t stamp_ms);

    //! Release the latch. Motion resumes only when a FRESH command arrives —
    //! releasing an e-stop must not resume the motion it interrupted.
    void release_estop();

    uint32_t accepted() const { return accepted_; }
    uint32_t rejected() const { return rejected_; }

    //! True once, when the command timeout has just fired. Cleared by reading,
    //! so the caller announces it exactly once.
    bool take_timeout_event();

private:
    Mode     mode_      = Mode::kIdle;
    double   v_mps_     = 0.0;
    double   omega_rps_ = 0.0;

    // 0 means "no command has EVER arrived", which is a different state from
    // "a command arrived and then stopped" and must not be treated as a fresh
    // command at boot.
    uint32_t last_cmd_ms_ = 0;
    bool     ever_cmd_    = false;

    bool        estop_     = false;
    EstopSource estop_src_ = EstopSource::kNone;

    uint32_t accepted_ = 0;
    uint32_t rejected_ = 0;
    bool     timeout_event_ = false;
};

}  // namespace hub
}  // namespace ugv

#endif  // UGV_SENSOR_HUB_COMMAND_HPP
