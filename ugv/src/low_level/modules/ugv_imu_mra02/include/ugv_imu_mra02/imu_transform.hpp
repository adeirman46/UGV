/*!
 * @file  imu_transform.hpp
 * @brief Turn a raw MRA02 reading into the horizontal, gravity-free vehicle
 *        acceleration the EKF's motion model is written against.
 *
 * This lives apart from the decoder, and apart from the application, for one
 * reason: it is the step that is wrong SILENTLY. A decoder that is wrong gives
 * checksum failures. A filter that is wrong diverges visibly. This gives a
 * number that looks like gentle acceleration and is actually the module being
 * bolted in at a slight angle — and three seconds of that is metres of position
 * error with nothing anywhere reporting a fault.
 *
 * So it is a pure function of its inputs, with no Arduino and no clock, and
 * `firmware/test/test_imu_transform` drives it with attitudes and mountings
 * whose answers are known. It is the only part of the inertial path that has
 * ground truth available, so it is the part that gets a test.
 *
 * ── The conversion ───────────────────────────────────────────────────────────
 *
 * The accelerometer measures gravity plus motion, in whatever attitude the
 * module is sitting at. A module tilted 5 degrees leaks 0.85 m/s^2 of gravity
 * into the horizontal plane, which integrates to ~3 m of error in 3 s and looks
 * exactly like a gentle push.
 *
 * Rotate the measurement into the module's world frame with its own quaternion,
 * subtract g from the vertical, then rotate the horizontal part back by the
 * module's own yaw. The two rotations CANCEL in azimuth, and that cancellation
 * is the whole design: nothing here depends on what the module believes north
 * is — only on its tilt, which it derives from gravity itself and which no
 * magnetic disturbance can spoil. Heading is the GNSS course's job, inside the
 * filter, where it can be weighted and rejected.
 */
#ifndef UGV_IMU_TRANSFORM_HPP
#define UGV_IMU_TRANSFORM_HPP

#include "ugv_imu_mra02/imu_mra02.hpp"

namespace ugv {
namespace imu {

//! Standard gravity, CODATA. The filter's vertical channel is nothing but this
//! subtraction, so it is named rather than written as a literal at the one site.
const double kStandardGravity = 9.80665;

/*!
 * @brief Everything about how the module is physically bolted into the vehicle.
 *
 * Two numbers, because two is how many independent ways a correct module in a
 * correct firmware still produces a wrong answer. Both defaults are for the
 * MRA02 mounted with its silkscreen x forward and y left, which is how the
 * reference vehicle carries it.
 */
struct Mounting
{
    /*! The MRA02's gyro is right-handed about a z axis that points UP, so a
     *  right turn — clockwise from above — reads negative. The filter's heading
     *  is clockwise from north, so it needs the opposite sign. Hence -1.
     *
     *  VERIFY IN TEN SECONDS, PARKED: watch the heading field of $UGVFUS and
     *  rotate the vehicle clockwise. It must count UP — 350 -> 0 -> 10. If it
     *  counts down, set this to +1. This is the constant that is wrong quietly;
     *  check it on the first drive of any new vehicle. */
    double yaw_rate_sign = -1.0;

    /*! Left is the convention the filter uses. A module whose silkscreen has y
     *  pointing right needs `false`. Getting it wrong sends every cornering
     *  acceleration sideways the wrong way — visible as the fused track cutting
     *  INSIDE bends that the raw GNSS track goes round the outside of. It
     *  matters less than the yaw sign only because GNSS speed corrects the
     *  velocity every second. */
    bool body_y_is_left = true;
};

//! The filter's input: planar acceleration in the vehicle frame, gravity gone.
struct PlanarMotion
{
    double ax = 0.0;        //!< m/s^2, + forward
    double ay = 0.0;        //!< m/s^2, + left (or + right if body_y_is_left is false)
    double yaw_rate = 0.0;  //!< rad/s, + CLOCKWISE — the filter's convention
    bool   valid = false;   //!< false when the sample carried no usable attitude
};

/*!
 * @brief Apply the conversion above to one decoded sample.
 *
 * Attitude comes from the module's own quaternion when it sent one, and is
 * rebuilt from its Euler angles otherwise — both are products of the module's
 * internal fusion, which carries a factory magnetometer calibration nothing here
 * could reproduce. A sample with neither is treated as level: wrong by whatever
 * the real tilt is, but a skipped filter step loses the yaw rate too, and losing
 * the yaw rate is worse.
 *
 * `valid` is false only when the sample has no accelerometer or no gyro at all.
 */
PlanarMotion to_vehicle_planar(const ImuSample& s, const Mounting& m);

/*! Yaw about z-up, in radians, extracted from a quaternion. Exposed because the
 *  status path reports it and a second implementation would be a second chance
 *  to disagree about handedness. */
double yaw_from_quaternion(double qw, double qx, double qy, double qz);

}  // namespace imu
}  // namespace ugv

#endif  // UGV_IMU_TRANSFORM_HPP
