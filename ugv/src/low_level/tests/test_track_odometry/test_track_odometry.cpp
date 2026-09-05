/*!
 * @file  test_track_odometry.cpp
 * @brief Tracked-vehicle odometry, against answers worked out by hand.
 *
 * Every case is either a number from the sprocket drawing, or one of the ways
 * this arithmetic is silently wrong: a wrong diameter, a missing gearbox, an
 * unsigned rpm integrated as forward motion, a dropout integrated as a timestep.
 */
#include "ugv_check.hpp"
#include "ugv_track_odometry/track_odometry.hpp"

#include <cmath>

using namespace ugv::odom;

namespace {

const double kPi = 3.14159265358979323846;

Drivetrain vehicle()
{
    Drivetrain d;                     // this vehicle: 298 mm pitch, 15:1
    return d;
}

//! Plain differential drive — the vehicle's actual model, and the default.
Chassis chassis()
{
    Chassis c;
    c.track_gauge_m = 1.333;      // as measured from the CAD
    c.longitudinal_slip = 1.0;
    return c;                     // icr_factor defaults to 1.0
}

/* ── Geometry ─────────────────────────────────────────────────────────────── */

// One sprocket revolution moves the track around its pitch circle: pi * D.
void test_sprocket_circumference()
{
    const Drivetrain d = vehicle();
    CHECK_NEAR(d.sprocket_pitch_diameter_m, 0.298, 1e-12);
    CHECK_NEAR(d.metres_per_sprocket_rev(), kPi * 0.298, 1e-12);
    CHECK_NEAR(d.metres_per_sprocket_rev(), 0.93619, 1e-5);
}

// v = pi * D * n / 60, through a 15:1 gearbox.
void test_track_speed_from_motor_rpm()
{
    const Drivetrain d = vehicle();

    CHECK_NEAR(d.track_speed_from_motor_rpm(0.0), 0.0, 1e-12);

    // 3000 motor rpm -> 200 sprocket rpm -> 200 * 0.93619 / 60 = 3.1206 m/s
    CHECK_NEAR(d.track_speed_from_motor_rpm(3000.0), 3.1206, 1e-3);
    // 1500 -> half of that; the relation is linear
    CHECK_NEAR(d.track_speed_from_motor_rpm(1500.0), 1.5603, 1e-3);
    // and signed: reverse rpm gives reverse speed
    CHECK_NEAR(d.track_speed_from_motor_rpm(-3000.0), -3.1206, 1e-3);
}

// The inverse must undo it exactly, or a speed controller and the odometry
// disagree about what a command means.
void test_rpm_round_trip()
{
    const Drivetrain d = vehicle();
    for (double v = -3.0; v <= 3.0; v += 0.25) {
        CHECK_NEAR(d.track_speed_from_motor_rpm(d.motor_rpm_from_track_speed(v)), v, 1e-9);
    }
}

/* The two diameters on the drawing are not interchangeable.
 *
 * 340 mm is over the tooth TIPS; the track rides the 298 mm pitch circle. Using
 * the larger over-reads every distance by 14%, which on a 1 km mission is 140 m
 * of accumulated error with nothing reporting a fault. */
void test_tip_diameter_would_over_read()
{
    Drivetrain pitch = vehicle();
    Drivetrain tip = vehicle();
    tip.sprocket_pitch_diameter_m = 0.340;

    const double v_pitch = pitch.track_speed_from_motor_rpm(3000.0);
    const double v_tip   = tip.track_speed_from_motor_rpm(3000.0);
    CHECK_NEAR(v_tip / v_pitch, 340.0 / 298.0, 1e-9);
    CHECK(v_tip / v_pitch > 1.14);
}

/* Skipping the gearbox is not a small error. At 1:1 a 3000 rpm motor implies
 * 168 km/h, which is the sanity check that catches it. */
void test_missing_gearbox_is_absurd()
{
    Drivetrain no_box = vehicle();
    no_box.gear_ratio = 1.0;
    const double kph = no_box.track_speed_from_motor_rpm(3000.0) * 3.6;
    CHECK(kph > 150.0);                                   // obviously wrong
    CHECK(vehicle().track_speed_from_motor_rpm(3000.0) * 3.6 < 15.0);   // plausible
}

/* ── Kinematics ───────────────────────────────────────────────────────────── */

void test_straight_line_has_no_rotation()
{
    const BodyVelocity bv = body_velocity(1.0, 1.0, chassis());
    CHECK(bv.valid);
    CHECK_NEAR(bv.vx, 1.0, 1e-12);
    CHECK_NEAR(bv.wz_tracks, 0.0, 1e-12);
}

/* The default IS textbook differential drive.
 *
 * Two motors, one per sprocket: w = (vR - vL) / gauge, with nothing else in it.
 * Asserted directly against the closed form so that a change to the default
 * icr_factor cannot quietly alter what the untouched model means. */
void test_default_is_textbook_differential_drive()
{
    const Chassis c = chassis();
    CHECK_NEAR(c.icr_factor, 1.0, 1e-12);

    for (double vl = -2.0; vl <= 2.0; vl += 0.5) {
        for (double vr = -2.0; vr <= 2.0; vr += 0.5) {
            const BodyVelocity bv = body_velocity(vl, vr, c);
            CHECK_NEAR(bv.vx, 0.5 * (vl + vr), 1e-12);
            CHECK_NEAR(bv.wz_tracks, (vr - vl) / c.track_gauge_m, 1e-12);
        }
    }
}

// Equal and opposite: a spin in place, no translation.
void test_spin_in_place()
{
    const BodyVelocity bv = body_velocity(-1.0, 1.0, chassis());
    CHECK_NEAR(bv.vx, 0.0, 1e-12);
    // Differential drive: (1 - -1) / 1.333 gauge.
    CHECK_NEAR(bv.wz_tracks, 2.0 / 1.333, 1e-9);
}

// Right track faster turns LEFT, which REP-103 counts as positive yaw.
void test_yaw_sign_follows_rep103()
{
    CHECK(body_velocity(0.5, 1.0, chassis()).wz_tracks > 0.0);
    CHECK(body_velocity(1.0, 0.5, chassis()).wz_tracks < 0.0);
}

/* The optional skid correction, when someone opts in.
 *
 * A track cannot pivot, so a real tracked vehicle turns a little slower than
 * differential drive predicts. Raising icr_factor models that; the default 1.0
 * leaves it off. */
void test_icr_factor_is_an_opt_in_correction()
{
    Chassis plain = chassis();            // 1.0, the default
    Chassis corrected = chassis();
    corrected.icr_factor = 1.5;

    const double w_plain = body_velocity(-1.0, 1.0, plain).wz_tracks;
    const double w_corr  = body_velocity(-1.0, 1.0, corrected).wz_tracks;

    CHECK(w_corr < w_plain);                     // slower, as skid implies
    CHECK_NEAR(w_plain / w_corr, 1.5, 1e-9);     // by exactly the factor
}

void test_longitudinal_slip_scales_distance()
{
    Chassis c = chassis();
    c.longitudinal_slip = 0.9;
    CHECK_NEAR(body_velocity(1.0, 1.0, c).vx, 0.9, 1e-12);
}

/* The CAN message reports an UNSIGNED rpm plus a gear. A vehicle in neutral
 * being pushed still reports rpm, and integrating that as forward motion is an
 * odometry that drives off while the vehicle sits still. */
void test_gear_supplies_the_sign()
{
    CHECK_NEAR(signed_rpm(1000.0, 1), 1000.0, 1e-12);    // forward
    CHECK_NEAR(signed_rpm(1000.0, 2), -1000.0, 1e-12);   // reverse
    CHECK_NEAR(signed_rpm(1000.0, 0), 0.0, 1e-12);       // neutral: NOT 1000
}

/* ── Integration ──────────────────────────────────────────────────────────── */

void test_drives_straight()
{
    TrackOdometry o(vehicle(), chassis());
    for (int i = 0; i < 100; ++i) o.update(1.0, 1.0, 0.0, true, 0.05);   // 5 s at 1 m/s

    CHECK_NEAR(o.x(), 5.0, 1e-6);
    CHECK_NEAR(o.y(), 0.0, 1e-9);
    CHECK_NEAR(o.yaw(), 0.0, 1e-9);
    CHECK_NEAR(o.distance_travelled_m(), 5.0, 1e-6);
}

// A quarter turn from the gyro, while driving: the pose must curve, and the
// midpoint integration must not cut the corner.
void test_curved_path_ends_where_geometry_says()
{
    TrackOdometry o(vehicle(), chassis());

    // 1 m/s, 0.5 rad/s -> radius 2 m. A quarter circle takes pi/2/0.5 seconds.
    const double dt = 0.001;
    const int steps = static_cast<int>((kPi / 2.0 / 0.5) / dt);
    for (int i = 0; i < steps; ++i) o.update(1.0, 1.0, 0.5, true, dt);

    CHECK_NEAR(o.yaw(), kPi / 2.0, 1e-3);
    // Quarter circle of radius 2 starting at the origin heading +x: (2, 2).
    CHECK_NEAR(o.x(), 2.0, 5e-3);
    CHECK_NEAR(o.y(), 2.0, 5e-3);
}

/* A dropout is a gap, not a very long timestep.
 *
 * Integrating half a second of the newest velocity after a lost CAN frame
 * teleports the pose, and a teleporting `odom` frame is precisely what REP-105
 * forbids — every consumer differentiating it sees an impossible acceleration. */
void test_dropouts_are_not_integrated()
{
    TrackOdometry o(vehicle(), chassis());
    CHECK(o.update(1.0, 1.0, 0.0, true, 0.05));
    const double x_before = o.x();

    CHECK(!o.update(5.0, 5.0, 0.0, true, 2.0));    // a 2 s gap
    CHECK(!o.update(1.0, 1.0, 0.0, true, 0.0));    // and a zero step
    CHECK(!o.update(1.0, 1.0, 0.0, true, -0.1));   // and a backwards clock
    CHECK_NEAR(o.x(), x_before, 1e-12);            // none of them moved it
}

void test_yaw_stays_wrapped()
{
    TrackOdometry o(vehicle(), chassis());
    for (int i = 0; i < 5000; ++i) o.update(0.0, 0.0, 3.0, true, 0.01);  // spin
    CHECK(o.yaw() > -kPi - 1e-9);
    CHECK(o.yaw() <= kPi + 1e-9);
}

/* The slip estimate: the disagreement between what the tracks claim about
 * rotation and what the gyro measures.
 *
 * Worth more than the yaw it came from — when they disagree, the tracks are
 * slipping, so `vx` is over-reading too, and this is the only on-board signal
 * that says the odometry should be trusted less. */
void test_slip_is_zero_when_tracks_and_gyro_agree()
{
    TrackOdometry o(vehicle(), chassis());
    // A turn the tracks and the gyro describe identically.
    const double w = body_velocity(-1.0, 1.0, chassis()).wz_tracks;
    for (int i = 0; i < 500; ++i) o.update(-1.0, 1.0, w, true, 0.02);
    CHECK_NEAR(o.slip_rate(), 0.0, 1e-6);
}

void test_slip_rises_when_the_tracks_spin()
{
    TrackOdometry o(vehicle(), chassis());
    // The tracks claim a hard turn; the gyro says the hull is barely rotating.
    for (int i = 0; i < 500; ++i) o.update(-1.0, 1.0, 0.1, true, 0.02);
    CHECK(o.slip_rate() > 1.0);
    CHECK(o.slip_ratio() > 0.4);
}

// Without a gyro the track estimate is used, and the slip signal is unavailable
// rather than falsely zero — there is nothing to compare against.
void test_no_gyro_falls_back_without_claiming_zero_slip()
{
    TrackOdometry o(vehicle(), chassis());
    for (int i = 0; i < 100; ++i) o.update(-1.0, 1.0, 0.0, false, 0.02);
    CHECK(std::fabs(o.yaw()) > 0.1);        // it did rotate, from the tracks
    CHECK_NEAR(o.slip_rate(), 0.0, 1e-12);  // untouched, not measured
}

void test_reset()
{
    TrackOdometry o(vehicle(), chassis());
    for (int i = 0; i < 100; ++i) o.update(1.0, 1.0, 0.1, true, 0.05);
    o.reset(1.0, 2.0, 0.5);
    CHECK_NEAR(o.x(), 1.0, 1e-12);
    CHECK_NEAR(o.y(), 2.0, 1e-12);
    CHECK_NEAR(o.yaw(), 0.5, 1e-12);
    CHECK_NEAR(o.distance_travelled_m(), 0.0, 1e-12);
}

}  // namespace

int main()
{
    test_sprocket_circumference();
    test_track_speed_from_motor_rpm();
    test_rpm_round_trip();
    test_tip_diameter_would_over_read();
    test_missing_gearbox_is_absurd();
    test_straight_line_has_no_rotation();
    test_default_is_textbook_differential_drive();
    test_spin_in_place();
    test_yaw_sign_follows_rep103();
    test_icr_factor_is_an_opt_in_correction();
    test_longitudinal_slip_scales_distance();
    test_gear_supplies_the_sign();
    test_drives_straight();
    test_curved_path_ends_where_geometry_says();
    test_dropouts_are_not_integrated();
    test_yaw_stays_wrapped();
    test_slip_is_zero_when_tracks_and_gyro_agree();
    test_slip_rises_when_the_tracks_spin();
    test_no_gyro_falls_back_without_claiming_zero_slip();
    test_reset();
    return ugv_check::report("track_odometry");
}
