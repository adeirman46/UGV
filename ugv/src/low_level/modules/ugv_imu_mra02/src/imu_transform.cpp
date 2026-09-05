#include "ugv_imu_mra02/imu_transform.hpp"

#include <math.h>

namespace ugv {
namespace imu {

double yaw_from_quaternion(double qw, double qx, double qy, double qz)
{
    return atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz));
}

PlanarMotion to_vehicle_planar(const ImuSample& s, const Mounting& m)
{
    PlanarMotion out;
    if (!s.has_accel || !s.has_gyro) return out;

    double qw = s.qw, qx = s.qx, qy = s.qy, qz = s.qz;

    if (!s.has_quat) {
        if (!s.has_euler) {
            // Level. Wrong by the real tilt, but a skipped step loses the yaw
            // rate as well, and heading drift costs more than a tilt does.
            qw = 1.0; qx = qy = qz = 0.0;
        } else {
            const double cr = cos(s.roll_rad * 0.5),  sr = sin(s.roll_rad * 0.5);
            const double cp = cos(s.pitch_rad * 0.5), sp = sin(s.pitch_rad * 0.5);
            const double cy = cos(s.yaw_rad * 0.5),   sy = sin(s.yaw_rad * 0.5);
            qw = cr * cp * cy + sr * sp * sy;
            qx = sr * cp * cy - cr * sp * sy;
            qy = cr * sp * cy + sr * cp * sy;
            qz = cr * cp * sy - sr * sp * cy;
        }
    }

    // The module ships a quaternion at ||q|| ~ 0.9983, not 1. Rotating with an
    // unnormalised quaternion scales the vector by ||q||^2 — here 0.3% of g,
    // which is 0.03 m/s^2 of phantom acceleration that never averages out.
    const double qn = sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
    if (qn > 1e-9) { qw /= qn; qx /= qn; qy /= qn; qz /= qn; }

    // Body -> world, without building a matrix:  v + 2 * q_vec x (q_vec x v + w*v)
    const double vx = s.ax, vy = s.ay, vz = s.az;
    const double t1x = qy * vz - qz * vy;
    const double t1y = qz * vx - qx * vz;
    const double t1z = qx * vy - qy * vx;
    const double ux = t1x + qw * vx, uy = t1y + qw * vy, uz = t1z + qw * vz;
    const double r1x = qy * uz - qz * uy;
    const double r1y = qz * ux - qx * uz;

    const double wx = vx + 2.0 * r1x;
    const double wy = vy + 2.0 * r1y;
    // The vertical channel — (vz + 2*(qx*uy - qy*ux)) - kStandardGravity — is
    // where gravity is removed, and it is not computed because the motion model
    // this feeds is two-dimensional. It is written out here so the reader sees
    // the omission is a decision about the road model, not an oversight: a
    // vehicle that needs slope will need this line and a third state.

    // Back into the vehicle's horizontal plane by the module's own yaw, which
    // cancels the azimuth of the rotation above.
    const double yaw = yaw_from_quaternion(qw, qx, qy, qz);
    const double c = cos(yaw), sn = sin(yaw);

    out.ax = wx * c + wy * sn;
    out.ay = -wx * sn + wy * c;
    if (!m.body_y_is_left) out.ay = -out.ay;

    out.yaw_rate = m.yaw_rate_sign * s.gz;
    out.valid = true;
    return out;
}

}  // namespace imu
}  // namespace ugv
