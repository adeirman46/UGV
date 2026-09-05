/*!
 * @file  test_imu_transform.cpp
 * @brief The gravity-removal and mounting conversion, against known answers.
 *
 * This is the only part of the inertial path where ground truth is available on
 * a desk, so it is the part that gets a test. Everything downstream — the EKF,
 * the fused position, the map — inherits whatever error starts here, and starts
 * it silently: a mis-compensated tilt is indistinguishable from gentle
 * acceleration in every plot anyone will look at.
 */
#include "ugv_check.hpp"
#include "ugv_imu_mra02/imu_transform.hpp"

#include <cmath>

using namespace ugv::imu;

namespace {

const double kG = kStandardGravity;

//! A sample whose attitude is a rotation of `angle` about the given axis, with
//! the accelerometer reading `body` in the module's own frame.
ImuSample make(double qw, double qx, double qy, double qz,
               double ax, double ay, double az, double gz = 0.0)
{
    ImuSample s;
    s.qw = qw; s.qx = qx; s.qy = qy; s.qz = qz; s.has_quat = true;
    s.ax = ax; s.ay = ay; s.az = az; s.has_accel = true;
    s.gz = gz;                      s.has_gyro = true;
    return s;
}

ImuSample about_z(double psi, double ax, double ay, double az)
{
    return make(std::cos(psi * 0.5), 0.0, 0.0, std::sin(psi * 0.5), ax, ay, az);
}

ImuSample about_y(double theta, double ax, double ay, double az)
{
    return make(std::cos(theta * 0.5), 0.0, std::sin(theta * 0.5), 0.0, ax, ay, az);
}

// A module sitting still and level reports exactly nothing.
void test_level_at_rest()
{
    const Mounting m;
    const PlanarMotion p = to_vehicle_planar(make(1, 0, 0, 0, 0, 0, kG), m);
    CHECK(p.valid);
    CHECK_NEAR(p.ax, 0.0, 1e-9);
    CHECK_NEAR(p.ay, 0.0, 1e-9);
}

/* The case the whole module exists for.
 *
 * A module bolted in 5 degrees nose-up, sitting perfectly still, has gravity
 * leaking into its body x axis: -g*sin(5deg) = -0.855 m/s^2. Fed to the filter
 * raw that is 0.85 m/s^2 of acceleration that never stops, which integrates to
 * about 3.8 m of position error in three seconds — and looks exactly like a
 * gentle push. The test asserts both halves: that the raw reading really is
 * that large, and that the conversion removes it.
 */
void test_tilt_is_not_acceleration()
{
    const Mounting m;
    for (int deg = 1; deg <= 25; ++deg) {
        const double th = deg * M_PI / 180.0;
        const double body_x = -kG * std::sin(th);
        const double body_z = kG * std::cos(th);

        // What a naive reader would have believed.
        if (deg == 5) CHECK_NEAR(std::fabs(body_x), 0.855, 0.01);

        const PlanarMotion p = to_vehicle_planar(about_y(th, body_x, 0.0, body_z), m);
        CHECK(p.valid);
        CHECK_NEAR(p.ax, 0.0, 1e-6);
        CHECK_NEAR(p.ay, 0.0, 1e-6);
    }
}

// Real forward acceleration survives, unscaled.
void test_forward_acceleration()
{
    const Mounting m;
    const PlanarMotion p = to_vehicle_planar(make(1, 0, 0, 0, 1.7, 0.0, kG), m);
    CHECK_NEAR(p.ax, 1.7, 1e-9);
    CHECK_NEAR(p.ay, 0.0, 1e-9);
}

/* The azimuth cancellation, which is the reason this can ignore the
 * magnetometer entirely.
 *
 * The module is rotated to an arbitrary heading and accelerating along its own
 * x axis. The answer must be the same at every heading — because the rotation
 * into the world frame and the rotation back by the module's own yaw cancel.
 * Nothing here depends on what the module thinks north is, and no magnetic
 * disturbance (a motor, a steel chassis, a power cable) can move this number.
 */
void test_heading_does_not_matter()
{
    const Mounting m;
    for (int deg = 0; deg < 360; deg += 7) {
        const double psi = deg * M_PI / 180.0;
        const PlanarMotion p = to_vehicle_planar(about_z(psi, 1.7, 0.0, kG), m);
        CHECK_NEAR(p.ax, 1.7, 1e-9);
        CHECK_NEAR(p.ay, 0.0, 1e-9);
    }
}

// The module ships a quaternion at ||q|| ~ 0.9983, not 1. Rotating with it
// unnormalised scales the vector by ||q||^2 — 0.34% of g here, which is a
// standing 0.033 m/s^2 that never averages out.
void test_unnormalised_quaternion()
{
    const Mounting m;
    const double k = 0.9983;
    ImuSample s = make(1.0 * k, 0.0, 0.0, 0.0, 0.0, 0.0, kG);
    const PlanarMotion p = to_vehicle_planar(s, m);
    CHECK_NEAR(p.ax, 0.0, 1e-6);
    CHECK_NEAR(p.ay, 0.0, 1e-6);
}

// Cornering, and the mounting flag that decides which way it goes.
void test_lateral_and_mounting()
{
    Mounting left;                       // y points left (default)
    Mounting right; right.body_y_is_left = false;

    const ImuSample s = make(1, 0, 0, 0, 0.0, 2.5, kG);
    CHECK_NEAR(to_vehicle_planar(s, left).ay,   2.5, 1e-9);
    CHECK_NEAR(to_vehicle_planar(s, right).ay, -2.5, 1e-9);
}

/* The constant that is wrong quietly.
 *
 * The MRA02's gyro is right-handed about z-up, so a clockwise (right) turn reads
 * NEGATIVE. The filter's heading is clockwise from north, so it needs the
 * opposite sign. A vehicle with this backwards drives a mirror image of its real
 * track and nothing reports a fault — see the ten-second parked check in
 * imu_transform.hpp.
 */
void test_yaw_rate_sign()
{
    Mounting def;                        // -1
    Mounting flipped; flipped.yaw_rate_sign = +1.0;

    ImuSample s = make(1, 0, 0, 0, 0, 0, kG);
    s.gz = -0.40;                        // module's reading during a RIGHT turn

    // Clockwise must come out positive for the filter's heading to count UP.
    CHECK(to_vehicle_planar(s, def).yaw_rate > 0.0);
    CHECK_NEAR(to_vehicle_planar(s, def).yaw_rate, 0.40, 1e-12);
    CHECK_NEAR(to_vehicle_planar(s, flipped).yaw_rate, -0.40, 1e-12);
}

// Euler angles are used when the module sent no quaternion, and must give the
// same answer as the quaternion would have.
void test_euler_fallback_matches_quaternion()
{
    const Mounting m;
    const double th = 8.0 * M_PI / 180.0;

    ImuSample e;
    e.has_accel = true; e.has_gyro = true; e.has_euler = true;
    e.roll_rad = 0.0; e.pitch_rad = th; e.yaw_rad = 0.9;
    e.ax = -kG * std::sin(th); e.ay = 0.0; e.az = kG * std::cos(th);

    const PlanarMotion p = to_vehicle_planar(e, m);
    CHECK(p.valid);
    CHECK_NEAR(p.ax, 0.0, 1e-6);
    CHECK_NEAR(p.ay, 0.0, 1e-6);
}

// No attitude at all: treated as level rather than skipped, because dropping
// the step would drop the yaw rate too, and heading drift costs more than tilt.
void test_no_attitude_still_yields_yaw_rate()
{
    const Mounting m;
    ImuSample s;
    s.has_accel = true; s.has_gyro = true;
    s.ax = 0.0; s.ay = 0.0; s.az = kG; s.gz = -0.25;

    const PlanarMotion p = to_vehicle_planar(s, m);
    CHECK(p.valid);
    CHECK_NEAR(p.yaw_rate, 0.25, 1e-12);
}

// A sample missing a channel is not usable, and says so instead of contributing
// a zero that looks measured.
void test_incomplete_sample_is_invalid()
{
    const Mounting m;
    ImuSample no_gyro;  no_gyro.has_accel = true;
    ImuSample no_accel; no_accel.has_gyro = true;
    CHECK(!to_vehicle_planar(no_gyro, m).valid);
    CHECK(!to_vehicle_planar(no_accel, m).valid);
    CHECK(!to_vehicle_planar(ImuSample(), m).valid);
}

}  // namespace

int main()
{
    test_level_at_rest();
    test_tilt_is_not_acceleration();
    test_forward_acceleration();
    test_heading_does_not_matter();
    test_unnormalised_quaternion();
    test_lateral_and_mounting();
    test_yaw_rate_sign();
    test_euler_fallback_matches_quaternion();
    test_no_attitude_still_yields_yaw_rate();
    test_incomplete_sample_is_invalid();
    return ugv_check::report("imu_transform");
}
