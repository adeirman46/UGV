#include "ugv_track_odometry/track_odometry.hpp"

#include <math.h>

namespace ugv {
namespace odom {

namespace {
const double kPi = 3.14159265358979323846;
//! Slip is a property of the ground, which changes over metres, not
//! milliseconds. This smooths a 50 Hz signal over roughly a second, so a single
//! noisy pair of readings cannot make the odometry declare itself untrustworthy.
const double kSlipFilterAlpha = 0.02;
}  // namespace

/* ── Drivetrain ───────────────────────────────────────────────────────────── */

double Drivetrain::metres_per_sprocket_rev() const
{
    return kPi * sprocket_pitch_diameter_m;
}

double Drivetrain::track_speed_from_motor_rpm(double motor_rpm) const
{
    if (gear_ratio == 0.0) return 0.0;
    const double sprocket_rpm = motor_rpm / gear_ratio;
    return metres_per_sprocket_rev() * sprocket_rpm / 60.0;
}

double Drivetrain::motor_rpm_from_track_speed(double track_speed_mps) const
{
    const double circumference = metres_per_sprocket_rev();
    if (circumference == 0.0) return 0.0;
    return (track_speed_mps * 60.0 / circumference) * gear_ratio;
}

/* ── Kinematics ───────────────────────────────────────────────────────────── */

BodyVelocity body_velocity(double v_left, double v_right, const Chassis& c)
{
    BodyVelocity out;

    // Forward speed is the mean, scaled by longitudinal slip: the tracks move
    // this much, the ground moves slightly less.
    out.vx = 0.5 * (v_left + v_right) * c.longitudinal_slip;

    // Differential drive: the speed difference across the gauge is the turn
    // rate. With icr_factor at its default 1.0 this is exactly
    //     w_z = (v_R - v_L) / track_gauge
    // and raising the factor applies the optional tracked-vehicle skid
    // correction. + is counter-clockwise, so the right track running faster
    // turns left, which is REP-103's positive.
    const double y_icr = c.icr_half_gauge_m();
    if (y_icr > 1e-6) {
        out.wz_tracks = (v_right - v_left) / (2.0 * y_icr);
        out.valid = true;
    }
    return out;
}

double signed_rpm(double unsigned_rpm, uint8_t gear)
{
    // 2 is reverse in the controller's encoding (bit pattern 10). Neutral (0)
    // returns zero rather than a magnitude: a vehicle in neutral that is being
    // pushed reports rpm, and integrating it as forward motion would be a lie in
    // whichever direction the encoding happened to pick.
    if (gear == 2) return -unsigned_rpm;
    if (gear == 1) return unsigned_rpm;
    return 0.0;
}

/* ── Integration ──────────────────────────────────────────────────────────── */

bool TrackOdometry::update(
    double v_left, double v_right, double gyro_wz, bool have_gyro, double dt)
{
    // A gap is a gap, not a very long timestep. Integrating half a second of the
    // newest velocity after a dropout teleports the pose, and a teleporting
    // `odom` frame is exactly what REP-105 says must never happen.
    if (dt <= 0.0 || dt > kMaxIntegrationDt) return false;

    const BodyVelocity bv = body_velocity(v_left, v_right, chassis_);
    if (!bv.valid) return false;

    last_wz_tracks_ = bv.wz_tracks;

    // Yaw from the gyro when there is one. See the header: y_ICR is a property
    // of the ground and no calibrated value stays right.
    const double wz = have_gyro ? gyro_wz : bv.wz_tracks;

    // The disagreement, low-passed. Worth more than the yaw it came from.
    if (have_gyro) {
        const double err = fabs(bv.wz_tracks - gyro_wz);
        slip_rate_ += kSlipFilterAlpha * (err - slip_rate_);
    }

    vx_ = bv.vx;
    wz_ = wz;

    // Midpoint (2nd-order Runge-Kutta) integration: advance the heading by half
    // the step, move along THAT heading, then complete the turn. Euler — moving
    // along the old heading for the whole step — cuts every corner, and the
    // error accumulates in one direction, so a loop never closes.
    const double yaw_mid = yaw_ + 0.5 * wz * dt;
    const double ds = vx_ * dt;

    x_ += ds * cos(yaw_mid);
    y_ += ds * sin(yaw_mid);
    yaw_ += wz * dt;

    // Wrapped to (-pi, pi]. Left unwrapped it grows without bound, and after a
    // few thousand turns a float's precision near the value is worse than the
    // heading itself.
    if (yaw_ > kPi) yaw_ -= 2.0 * kPi;
    else if (yaw_ < -kPi) yaw_ += 2.0 * kPi;

    distance_m_ += fabs(ds);
    return true;
}

double TrackOdometry::slip_ratio() const
{
    // Normalised by the turn rate, so a slow turn and a fast one are comparable.
    // The floor stops a near-zero denominator turning sensor noise into a large
    // ratio while driving straight — 0.05 rad/s is about 3 deg/s, below any
    // deliberate turn.
    const double reference = fabs(last_wz_tracks_) > 0.05 ? fabs(last_wz_tracks_) : 0.05;
    return slip_rate_ / reference;
}

void TrackOdometry::reset(double x, double y, double yaw)
{
    x_ = x;
    y_ = y;
    yaw_ = yaw;
    vx_ = wz_ = 0.0;
    distance_m_ = 0.0;
    slip_rate_ = 0.0;
    last_wz_tracks_ = 0.0;
}

}  // namespace odom
}  // namespace ugv
