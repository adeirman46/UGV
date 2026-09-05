/*!
 * @file  track_odometry.hpp
 * @brief Odometry for a TRACKED vehicle, which is not the same problem as a
 *        wheeled one.
 *
 * Two chains, and only the first of them is honest arithmetic:
 *
 *   motor rpm  --(gearbox)-->  sprocket rpm  --(pitch circle)-->  track speed
 *   track speeds (L,R)  --(skid-steer)-->  body velocity (vx, wz)
 *
 * The first chain is geometry and is exact once two numbers are known. The
 * second is a MODEL of how a tracked vehicle turns, and it is approximate in a
 * way that matters — see "Why yaw comes from the gyro" below.
 *
 * ══ 1. Sprocket to track speed ═══════════════════════════════════════════════
 *
 *     v_track = pi * D_pitch * n_sprocket / 60          [m/s, rpm]
 *     n_sprocket = n_motor / gear_ratio
 *
 * For this vehicle's 298 mm pitch diameter the circumference is 0.9362 m, so one
 * sprocket revolution moves the track 0.9362 m and
 *
 *     v_track [m/s] = 0.015603 * n_sprocket [rpm]
 *
 * ── Which diameter ───────────────────────────────────────────────────────────
 *
 * The sprocket drawing gives two: 298 mm and 340 mm. The larger is over the
 * tooth TIPS and is not the one that moves the track. Track pins sit on the
 * PITCH circle, so 298 mm is the number that belongs here — but only as a
 * starting value. The effective diameter is smaller than nominal when the track
 * is loose, larger when a worn sprocket lets pins ride high, and both change
 * with tension. It is a parameter to calibrate, not a constant to trust; see
 * docs/odometry.md.
 *
 * ── The gear ratio is NOT in the vendor documents ────────────────────────────
 *
 * The CAN protocol reports MOTOR rpm (PGN 0x0F560, byte 3-4). Nothing published
 * says how many motor revolutions make one sprocket revolution. Get it wrong and
 * every distance is wrong by that factor, with nothing anywhere reporting a
 * fault. Two ways to find it, both in docs/odometry.md: drive a measured
 * distance, or compare against the controller's own `vehicle_speed_kph`.
 *
 * ══ 2. Track speeds to body velocity ═════════════════════════════════════════
 *
 * DIFFERENTIAL DRIVE. Two motors, one per sprocket, left and right — the same
 * model as a wheeled differential robot:
 *
 *     v_x = (v_R + v_L) / 2
 *     w_z = (v_R - v_L) / B                             B = track gauge
 *
 * That is what this module computes by default, and it is the right starting
 * point for this vehicle.
 *
 * ── One correction available when you want it ────────────────────────────────
 *
 * A track is not a wheel in one respect: it cannot pivot. To rotate the hull it
 * must slide sideways across the ground along its whole contact length, so a
 * real tracked vehicle turns somewhat slower than the equation above predicts.
 * The effect is modelled by letting the effective gauge grow:
 *
 *     w_z = (v_R - v_L) / (2 * y_ICR),      y_ICR >= B/2
 *
 * `icr_factor` is y_ICR as a multiple of B/2, and it DEFAULTS TO 1.0 — plain
 * differential drive, no correction. It is a measurement rather than a constant
 * (grass and concrete give different answers), so raise it only once you have
 * driven the circle in docs/odometry.md and have a number for your surface.
 *
 * ══ Why yaw comes from the gyro ══════════════════════════════════════════════
 *
 * Because `y_ICR` is a property of the GROUND, not of the vehicle, no calibrated
 * value is right for long. A vehicle that drives off tarmac onto wet grass has a
 * different one, and nothing on board can tell it that.
 *
 * So: take `v_x` from the tracks, and take `w_z` from the IMU. That is not a
 * compromise, it is the correct division of labour — a MEMS gyro measures yaw
 * rate directly, to a fraction of a degree per second, with no dependence on
 * what is under the tracks.
 *
 * The track-derived yaw is still computed, and its DISAGREEMENT with the gyro is
 * published as a slip estimate. That number is worth more than the yaw it came
 * from: when the tracks and the gyro disagree about rotation, the tracks are
 * slipping — which means `v_x` is over-reading too, and the odometry should be
 * trusted less. It is the only on-board signal that says so.
 *
 * ══ What this is for ═════════════════════════════════════════════════════════
 *
 * `odom -> base_link`: a pose that is smooth and continuous, which is what a
 * controller differentiates. It DRIFTS, and that is expected — bounding the
 * drift is the job of `map -> odom`, from GNSS or LiDAR. See docs/algorithms.md.
 *
 * No Arduino, no heap: this compiles into the firmware and into a host test.
 */
#ifndef UGV_TRACK_ODOMETRY_HPP
#define UGV_TRACK_ODOMETRY_HPP

#include <stdint.h>

namespace ugv {
namespace odom {

/*! The drivetrain, from motor shaft to ground.
 *
 *  Defaults are this vehicle's, measured from the sprocket drawing. Both of the
 *  first two MUST be checked on the real machine before any distance is
 *  believed. */
struct Drivetrain
{
    /*! Sprocket PITCH diameter in metres — where the track pins ride, not the
     *  tooth tips. 0.298 m for this vehicle; the 0.340 m in the drawing is over
     *  the tips and would over-read every distance by 14%. */
    double sprocket_pitch_diameter_m = 0.298;

    /*! Motor revolutions per sprocket revolution. 15:1 on this vehicle.
     *
     *  It is not in the vendor documents — the CAN protocol reports MOTOR rpm
     *  (PGN 0x0F560, bytes 3-4) and says nothing about the gearbox. Getting it
     *  wrong scales every distance by that factor with nothing reporting a
     *  fault, so it is worth knowing what a wrong one looks like: at 1.0, a
     *  3000 rpm motor implies 168 km/h. At 15, it implies 11.2 km/h, which is a
     *  tracked UGV. That sanity check is the cheapest calibration there is, and
     *  `docs/odometry.md` has the two that follow it. */
    double gear_ratio = 15.0;

    //! Track length, from the drawing. Not used by the kinematics; carried so
    //! that a consumer estimating ground-contact length has it in one place.
    double track_length_m = 1.934;

    //! Metres of track per sprocket revolution.
    double metres_per_sprocket_rev() const;

    //! Track speed [m/s] from motor speed [rpm]. Signed: pass a signed rpm.
    double track_speed_from_motor_rpm(double motor_rpm) const;

    //! The inverse, for a controller that has a speed and wants a command.
    double motor_rpm_from_track_speed(double track_speed_mps) const;
};

/*! How the hull turns.
 *
 *  `track_gauge_m` MUST be measured on the vehicle — centre of the left track to
 *  centre of the right. The default here is a placeholder and is almost
 *  certainly wrong for yours. */
struct Chassis
{
    /*! Centre-to-centre distance between the two tracks, metres.
     *
     *  1.333 m, MEASURED from the CAD — see ugv_description. It was 0.600 m
     *  while that was a placeholder, and the difference matters: yaw rate is
     *  (v_R - v_L) / gauge, so a gauge that is 2.2x too small reports a turn
     *  2.2x too fast. Nothing would have flagged it; the vehicle would simply
     *  have believed it was spinning when it was not. */
    double track_gauge_m = 1.333;

    /*! Skid correction, as a multiple of the geometric half-gauge.
     *
     *  1.0 (the default) is TEXTBOOK DIFFERENTIAL DRIVE:
     *
     *      w_z = (v_R - v_L) / track_gauge
     *
     *  which is the model this vehicle is built on — two motors, one per
     *  sprocket, exactly like a wheeled differential robot.
     *
     *  Raising it is the optional tracked-vehicle correction. A track cannot
     *  pivot the way a wheel does; to rotate the hull it has to slide sideways
     *  along its contact length, so the real vehicle turns a little slower than
     *  the equation predicts. How much depends on the surface, so it is a
     *  measurement, not a constant — leave it at 1.0 until you have driven the
     *  circle in docs/odometry.md and have a number.
     *
     *  Only affects the track-derived yaw, which is a diagnostic here: the
     *  pose's yaw comes from the gyro. */
    double icr_factor = 1.0;

    /*! Longitudinal slip: ground distance per unit of track distance.
     *
     *  1.0 = no slip. Tracks slip forward too, most on loose ground and under
     *  acceleration; 0.95 to 1.0 is typical on firm ground. This scales every
     *  distance the odometry reports, so it is the second thing to calibrate
     *  after the gear ratio — and the two are indistinguishable from a single
     *  straight-line test, which is why the procedure uses two. */
    double longitudinal_slip = 1.0;

    //! y_ICR in metres.
    double icr_half_gauge_m() const { return 0.5 * track_gauge_m * icr_factor; }
};

//! Body-frame velocity: REP-103, x forward, z up, yaw positive counter-clockwise.
struct BodyVelocity
{
    double vx = 0.0;         //!< m/s, + forward
    double wz_tracks = 0.0;  //!< rad/s from the tracks — a DIAGNOSTIC, see header
    bool   valid = false;
};

//! Track speeds to body velocity. `v_left`/`v_right` are signed, m/s.
BodyVelocity body_velocity(double v_left, double v_right, const Chassis& c);

/*! Motor speed as the CAN message gives it: an UNSIGNED rpm plus a gear.
 *
 *  The controller reports magnitude only, so a vehicle rolling backwards in
 *  neutral reports a positive number. Applying the gear here means no caller can
 *  forget to — and forgetting is an odometry that drives forwards while the
 *  vehicle reverses. */
double signed_rpm(double unsigned_rpm, uint8_t gear);

/*!
 * @brief Integrates a pose, and says how much to trust it.
 *
 * Yaw comes from the gyro when one is supplied, and from the tracks otherwise.
 * The two are always compared, and the disagreement is the slip estimate.
 */
class TrackOdometry
{
public:
    TrackOdometry(const Drivetrain& d, const Chassis& c) : drive_(d), chassis_(c) {}

    /*!
     * One step.
     *
     * @param v_left,v_right  signed track speeds, m/s
     * @param gyro_wz         yaw rate from the IMU, rad/s, + counter-clockwise.
     *                        Pass `have_gyro=false` and this falls back to the
     *                        track estimate — correct on flat ground, and wrong
     *                        by a factor on grass.
     * @param dt              seconds. Steps with dt <= 0 or absurdly large dt
     *                        are IGNORED rather than integrated: a dropped CAN
     *                        frame that resumes half a second later would
     *                        otherwise be integrated as half a second of the new
     *                        velocity, which teleports the pose.
     * @return false if the step was ignored.
     */
    bool update(double v_left, double v_right, double gyro_wz, bool have_gyro, double dt);

    //! Pose in the odom frame, metres and radians.
    double x() const { return x_; }
    double y() const { return y_; }
    double yaw() const { return yaw_; }

    double vx() const { return vx_; }
    double wz() const { return wz_; }

    //! Distance travelled along the path, metres. Monotonic — it counts
    //! reversing as distance, because it exists to measure wear and coverage.
    double distance_travelled_m() const { return distance_m_; }

    /*! How much the tracks and the gyro disagree about yaw rate, rad/s,
     *  low-pass filtered.
     *
     *  Near zero: the tracks are gripping and `vx` can be believed.
     *  Large: the tracks are slipping, `vx` is over-reading, and the odometry
     *  should be weighted down — this is the only on-board signal that says so.
     *  It also grows if `icr_factor` is simply wrong, which is exactly how the
     *  calibration in docs/odometry.md uses it. */
    double slip_rate() const { return slip_rate_; }

    //! `slip_rate` as a fraction of the commanded turn rate: unitless, and
    //! comparable across fast and slow turns. 0 = perfect, 1 = the tracks
    //! disagree with the gyro by as much as the turn itself.
    double slip_ratio() const;

    void reset(double x = 0.0, double y = 0.0, double yaw = 0.0);

    const Drivetrain& drivetrain() const { return drive_; }
    const Chassis& chassis() const { return chassis_; }

private:
    Drivetrain drive_;
    Chassis    chassis_;

    double x_ = 0.0, y_ = 0.0, yaw_ = 0.0;
    double vx_ = 0.0, wz_ = 0.0;
    double distance_m_ = 0.0;
    double slip_rate_ = 0.0;
    double last_wz_tracks_ = 0.0;
};

//! Largest dt that is integrated. Beyond this the gap is treated as a dropout.
//! 0.2 s is ten missed 50 ms CAN frames — long past "a frame was late".
const double kMaxIntegrationDt = 0.2;

}  // namespace odom
}  // namespace ugv

#endif  // UGV_TRACK_ODOMETRY_HPP
