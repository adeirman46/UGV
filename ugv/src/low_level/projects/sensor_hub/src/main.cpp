/*!
 * @file  main.cpp
 * @brief sensor_hub — the UGV's low-level node.
 *
 * Both sensors are wired to this board, so this is where they are read, fused
 * and timestamped, and it is the only place in the vehicle where "when did this
 * sample happen" has an honest answer: `dt` is measured by the MCU that received
 * the bytes, not inferred after a USB round trip and a host scheduler delay.
 *
 *   Yahboom MRA02 10-axis IMU   USART3   25 Hz   ─┐
 *                                                 ├─ EKF ─> $UGVFUS at 25 Hz
 *   DFRobot GNSS-RTK rover      USART1    1 Hz   ─┘
 *
 *   Host (Jetson / DGX / laptop)  USART2, ST-LINK VCP, 115200
 *       out:  $UGVIMU  $UGVGNS  $UGVFUS  $UGVSTA  $UGVACK
 *       in:   $UGVCMD  $UGVEST  $UGVCFG
 *
 * This file is scheduling and wiring, and deliberately nothing else. The wire
 * format is publisher.cpp, the safety rules are command.cpp, the physical
 * assumptions are config.hpp, and the maths is in lib/. Each of those can be
 * reviewed without reading this one.
 *
 * ── What each sensor contributes, and why neither is enough ──────────────────
 *
 *   GNSS  absolute position, once a second, stepping a metre or two between
 *         fixes, and no idea which way the vehicle points when it is stopped
 *   IMU   acceleration and yaw rate at 25 Hz, smooth and honest about every
 *         small change in motion — but its errors integrate, so alone it walks
 *         away within a minute
 *
 * The filter keeps both: GNSS anchors the absolute position and bounds the
 * drift, the IMU fills in the second between fixes and carries the heading
 * through a stop, a tunnel or a row of buildings.
 *
 * ── RTK is optional ──────────────────────────────────────────────────────────
 *
 * With no base station broadcasting, the rover solves standalone at quality 1 —
 * metre-level rather than centimetre-level — and reports an accuracy that says
 * so. The filter weights each fix by that number, so nothing here changes when
 * a base station does arrive: the same fix simply pulls harder.
 *
 *     pio run -e sensor_hub -t upload && pio device monitor
 */
#include <Arduino.h>
#include <math.h>

#include "command.hpp"
#include "config.hpp"
#include "status.hpp"

#include "ugv_ekf/ekf.hpp"
#include "ugv_gnss_rtk/gnss_rtk.hpp"
#include "ugv_imu_mra02/imu_mra02.hpp"
#include "ugv_imu_mra02/imu_transform.hpp"

#include "ugv_uros/uros_link.hpp"

using namespace ugv;

namespace {

/* ─── Hardware ───────────────────────────────────────────────────────────── */

HardwareSerial ImuPort(UGV_IMU_RX_PIN, UGV_IMU_TX_PIN);
HardwareSerial GnssPort(UGV_GNSS_RX_PIN, UGV_GNSS_TX_PIN);

imu::Mra02Decoder   g_imu;
gnss::RtkRoverUart  g_gnss(GnssPort, UGV_GNSS_BAUD, UGV_GNSS_USE_RTK != 0);
nav::GpsImuEkf      g_ekf;

hub::CommandHandler g_cmd;   //!< the safety layer; commands arrive via micro-ROS

/*! micro-ROS on USART2 — `Serial`, the ST-LINK virtual COM port.
 *
 *  ONE USB CABLE does everything: SWD flashing and the ROS 2 link both run over
 *  the ST-LINK, so the vehicle needs no second adapter and no second wire. */
uros::Link g_uros(&Serial, "ugv_mcu", "/ugv");
uint32_t g_uros_cmd_stamp = 0;
uint32_t g_uros_estop_stamp = 0;

const imu::Mounting kMounting = { UGV_YAW_RATE_SIGN, UGV_BODY_Y_IS_LEFT != 0 };

/* ─── IMU baud discovery ──────────────────────────────────────────────────────
 *
 * The factory rate is 115200, but a module that has been reconfigured — or a
 * different part in the same footprint — is not silent, it delivers a steady
 * stream of bytes that never decode. So the test is "do whole checksummed frames
 * arrive", not "are there bytes"; the byte count is kept anyway, because bytes-
 * but-no-frames (a baud problem) and no-bytes-at-all (power, ground, or the TX/RX
 * pair not crossed) need completely different actions.
 *
 * The sweep is spread across loop iterations rather than run as a loop of its
 * own. An earlier version did scan in a tight loop and it was wrong in a way
 * worth recording: six candidates at 400 ms each is 2.4 s during which nothing
 * else runs, repeated every 3 s with the IMU unplugged — the fused output fell
 * from 25 Hz to about 4 Hz and a third of the GNSS fixes were never read. A
 * diagnostic that degrades the system it is diagnosing is worse than none.
 */
const uint32_t kImuBauds[] = { UGV_IMU_BAUD, 115200, 9600, 921600, 57600, 38400, 19200 };
const size_t   kImuBaudN   = sizeof(kImuBauds) / sizeof(kImuBauds[0]);
const uint32_t kImuProbeMs = 400;
const uint32_t kImuSweepGapMs = 3000;

bool     g_probing = false;
size_t   g_probe_idx = 0;
uint32_t g_probe_until_ms = 0;
uint32_t g_next_sweep_ms = 0;
/*! The baud at which IMU frames are currently DECODING — 0 when none are.
 *
 *  Maintained wherever a frame is decoded, not only where the probe succeeds.
 *  It used to be written only by service_probe(), and that made it lie in the
 *  most common case there is: an IMU already at the factory baud starts
 *  delivering the instant the port opens, so `g_last_imu_ms` is set on the first
 *  sample, `maybe_start_probe()` returns early for ever, the probe never runs,
 *  and this stayed 0 — while frames arrived at 24 Hz with zero bad ones.
 *
 *  filter_state() reads it, so a perfectly healthy vehicle reported `degraded`
 *  indefinitely, with no event explaining why, because nothing had gone wrong.
 *  A working sensor that reports itself broken is worse than a broken one: it
 *  trains you to ignore the field. */
uint32_t g_imu_baud = 0;

//! The baud the port is currently open at, whether or not anything is arriving.
uint32_t g_imu_listen_baud = 0;
uint32_t g_imu_bytes = 0;

/* ─── Live state ─────────────────────────────────────────────────────────── */

uint32_t g_last_imu_ms = 0;       //!< sensor timestamp of the last sample

/* The most recent of each, kept for micro-ROS.
 *
 * `pop()` CONSUMES a sample and the EKF is the one that must have it, so
 * micro-ROS cannot pop for itself — a second consumer would take every other
 * reading and both would run at half rate. These are written as the EKF
 * consumes, which costs one copy and keeps a single owner of the queue. */
imu::ImuSample g_last_imu{};
bool     g_have_last_imu = false;
double   g_last_fix_lat = 0.0, g_last_fix_lon = 0.0, g_last_fix_alt = 0.0;
double   g_last_fix_accuracy = 0.0;
uint32_t g_last_predict_ms = 0;
uint32_t g_last_status_ms = 0;
uint8_t  g_gnss_quality = 0;
double   g_imu_hz = 0.0;

//! Rates are MEASURED, never assumed. An assumed rate makes the health line
//! useless as a health check — the one number that would have said "this is
//! wrong" instead says whatever the constant said.
template <uint32_t WindowMs>
class RateMeter
{
public:
    void tick()
    {
        ++count_;
        const uint32_t now = millis();
        if (now - window_start_ < WindowMs) return;
        hz_ = static_cast<double>(count_) * 1000.0 / static_cast<double>(now - window_start_);
        count_ = 0;
        window_start_ = now;
    }
    //! Decays to zero when nothing has ticked, so a dead sensor reads 0.0 rather
    //! than holding the last healthy rate for ever.
    void expire()
    {
        if (millis() - window_start_ > WindowMs * 2) { hz_ = 0.0; window_start_ = millis(); count_ = 0; }
    }
    double hz() const { return hz_; }
private:
    uint32_t count_ = 0;
    uint32_t window_start_ = 0;
    double   hz_ = 0.0;
};

RateMeter<2000>  g_imu_rate;
RateMeter<10000> g_gnss_rate;

/* ─── Loop timing ────────────────────────────────────────────────────────────
 * The WORST single iteration in the last second, in milliseconds.
 *
 * Not a CPU percentage. This firmware used to report one, computed as
 * time-inside-loop() over wall-clock — and on a bare-metal super-loop that is
 * always ~100%, because Arduino's main() calls loop() in a tight while(1) and
 * there is no idle time for the ratio to measure. It read 99% on a healthy board
 * and 90% on a starved one. A metric that cannot tell those apart is worse than
 * none, because someone eventually trusts it.
 *
 * The worst iteration is the number that means something: it is the latency
 * floor for the e-stop, and a blocking sensor call shows up as one large value
 * rather than as a percentage that was already pinned at the top.
 */
uint32_t g_loop_max_us = 0;
uint32_t g_loop_max_ms = 0;

void imu_listen_at(uint32_t baud)
{
    ImuPort.end();
    ImuPort.begin(baud);
    g_imu.reset();
    g_imu_listen_baud = baud;
    // NOT g_imu_baud: nothing is decoding yet. That distinction is the whole
    // point of keeping the two apart — one is what we are listening to, the
    // other is what is actually working.
    g_imu_baud = 0;
}

void service_probe()
{
    if (!g_probing) return;

    if (g_imu.frames_ok() >= 2) {          // two clean frames: this is the rate
        g_probing = false;
        const uint32_t found = kImuBauds[g_probe_idx];
        if (found != g_imu_baud) {
            char msg[64];
            snprintf(msg, sizeof(msg), "imu-ok,mra02,baud=%lu",
                     static_cast<unsigned long>(found));
            g_uros.event(msg);
        }
        g_imu_baud = found;

        // millis(), NOT 0. This line was `g_last_imu_ms = 0` and it livelocked
        // the IMU on real hardware:
        //
        //   probe succeeds -> g_last_imu_ms = 0
        //   maybe_start_probe() guards on `g_last_imu_ms != 0`, so with 0 it
        //   falls through to the sweep-gap check; if that gap has expired it
        //   starts a NEW sweep immediately
        //   the sweep calls imu_listen_at(), which does ImuPort.end()/begin()
        //   -> the port is reset before a single sample arrives
        //   -> g_last_imu_ms is never set, so the next pass repeats
        //
        // It presented as `imu-lost,after=26177ms` — the "after" being the whole
        // uptime, which is the tell: nothing had EVER been received. 65 of those
        // a second, a filter stuck in `degraded`, and an IMU rate of 1.0 Hz on a
        // module that is working perfectly. Whether it happened at all depended
        // on where millis() was when the first probe finished, which is why it
        // survived several bench runs before appearing.
        //
        // Starting the silence timer from now gives the module a full
        // UGV_IMU_SILENT_MS to deliver its first sample. dt is unaffected: that
        // is tracked by a separate `prev_ms` inside service_imu().
        g_last_imu_ms = millis();
        g_next_sweep_ms = millis() + kImuSweepGapMs;
        return;
    }

    if (static_cast<int32_t>(millis() - g_probe_until_ms) < 0) return;

    if (++g_probe_idx < kImuBaudN) {
        imu_listen_at(kImuBauds[g_probe_idx]);
        g_probe_until_ms = millis() + kImuProbeMs;
        return;
    }

    g_probing = false;
    char msg[144];
    if (g_imu_bytes == 0) {
        snprintf(msg, sizeof(msg),
                 "imu-silent,bytes=0,check=tx-to-mcu-rx|gnd-common|power,"
                 "continuing=gnss-only");
    } else {
        snprintf(msg, sizeof(msg),
                 "imu-undecoded,bytes=%lu,frames-bad=%lu,"
                 "check=not-an-mra02|framing,continuing=gnss-only",
                 static_cast<unsigned long>(g_imu_bytes),
                 static_cast<unsigned long>(g_imu.frames_bad()));
    }
    g_uros.event(msg);

    g_imu_baud = 0;
    g_next_sweep_ms = millis() + kImuSweepGapMs;
    imu_listen_at(kImuBauds[0]);            // park at the factory rate, keep listening
}

void maybe_start_probe()
{
    if (g_probing) return;

    const uint32_t now = millis();
    if (g_last_imu_ms != 0 && now - g_last_imu_ms < UGV_IMU_SILENT_MS) return;
    if (static_cast<int32_t>(now - g_next_sweep_ms) < 0) return;

    if (g_imu_baud != 0) {
        char msg[64];
        snprintf(msg, sizeof(msg), "imu-lost,after=%lums,continuing=gnss-only",
                 static_cast<unsigned long>(now - g_last_imu_ms));
        g_uros.event(msg);
        g_imu_baud = 0;
    }
    g_probing   = true;
    g_probe_idx = 0;
    g_imu_bytes = 0;
    imu_listen_at(kImuBauds[0]);
    g_probe_until_ms = now + kImuProbeMs;
}

void service_imu()
{
    uint8_t buf[128];
    while (ImuPort.available() > 0) {
        size_t n = 0;
        while (ImuPort.available() > 0 && n < sizeof(buf)) {
            buf[n++] = static_cast<uint8_t>(ImuPort.read());
        }
        g_imu_bytes += n;
        g_imu.feed(buf, n);
    }

    imu::ImuSample s;
    while (g_imu.pop(s)) {
        g_imu_rate.tick();
        g_last_imu_ms = s.stamp_ms;
        g_last_imu = s;
        g_have_last_imu = true;

        // A decoded frame IS the evidence that this baud works — the only
        // evidence there is. Recording it here rather than only in the probe's
        // success path is what makes the variable mean what its name says, and
        // what stops a healthy IMU that never needed probing from reporting
        // itself degraded for ever.
        g_imu_baud = g_imu_listen_baud;


        static uint32_t prev_ms = 0;
        double dt = 0.0;
        if (prev_ms != 0 && s.stamp_ms > prev_ms) {
            dt = static_cast<double>(s.stamp_ms - prev_ms) * 1e-3;
        }
        prev_ms = s.stamp_ms;

        if (!g_ekf.initialised() || dt <= 0.0) continue;

        const imu::PlanarMotion p = imu::to_vehicle_planar(s, kMounting);
        if (!p.valid) continue;

        g_ekf.predict(p.ax, p.ay, p.yaw_rate, dt);
        g_last_predict_ms = millis();

        g_imu_hz = g_imu_rate.hz();
    }
}

/*! The receiver solves at 1 Hz, so polling it faster buys nothing and costs a
 *  great deal: each poll is several register reads over the UART, and the
 *  DFRobot library waits up to 200 ms for a reply that does not come.
 *
 *  Measured on the bench, same board, same modules:
 *
 *      poll rate   loop occupancy   IMU rate   bad frames
 *      unpaced           99%          20.6 Hz    9 per second
 *      10 Hz             91%          23.5 Hz    0
 *      5 Hz              see below
 *
 *  Unpaced, the GNSS driver was starving the inertial half of the very filter it
 *  feeds. 5 Hz still oversamples the receiver's 1 Hz solution five times over,
 *  so no fix is ever missed, and it leaves the loop to the IMU — which is the
 *  half that actually needs the time. */
const uint32_t kGnssPollPeriodMs = 200;

void service_gnss()
{
    static uint32_t last_poll_ms = 0;
    const uint32_t now_ms = millis();
    if (now_ms - last_poll_ms < kGnssPollPeriodMs) return;
    last_poll_ms = now_ms;

    if (!g_gnss.ready()) {
        static gnss::Health reported = gnss::Health::kBooting;
        if (!g_gnss.begin() && g_gnss.health() != reported) {
            reported = g_gnss.health();
            char msg[128];
            snprintf(msg, sizeof(msg),
                     "gnss=%s,check=uart-switch|tx-rx-crossed|power,continuing=imu-only",
                     gnss::health_name(reported));
            g_uros.event(msg);
        }
        return;
    }

    gnss::Fix f;
    if (!g_gnss.poll(f)) return;

    g_gnss_rate.tick();
    g_gnss_quality = f.quality;
    g_last_fix_lat = f.lat_deg;
    g_last_fix_lon = f.lon_deg;
    g_last_fix_alt = f.alt_m;
    g_last_fix_accuracy = f.accuracy_m;

    if (!g_ekf.initialised()) {
        // The first fix defines the tangent-plane origin. Heading is seeded from
        // the course only if the vehicle was actually moving — a stationary
        // receiver's course wanders over the whole circle, and seeding from that
        // starts the filter pointing at random.
        const bool moving = f.have_course && f.have_speed && f.speed_ms > 2.0;
        g_ekf.initialise(f.lat_deg, f.lon_deg, f.course_deg, moving);
        g_uros.event(moving ? "filter=running,origin-set,heading-from-course"
                           : "filter=running,origin-set,heading-unknown");
        return;
    }

    g_ekf.update_position(f.lat_deg, f.lon_deg, f.accuracy_m);
    if (f.have_speed) {
        g_ekf.update_velocity(f.speed_ms, f.course_deg, f.have_course);
    }
}

//! Step the filter on a plain constant-velocity model when the IMU has nothing
//! to say, so the position keeps moving between GNSS fixes instead of freezing.
//! A frozen position is more dangerous than a coasting one: it looks correct.
void coast_predict()
{
    if (!g_ekf.initialised()) return;

    const uint32_t now = millis();
    if (g_last_predict_ms == 0) { g_last_predict_ms = now; return; }

    const uint32_t gap = now - g_last_predict_ms;
    if (gap < UGV_COAST_PERIOD_MS) return;

    g_ekf.predict(0.0, 0.0, 0.0, gap * 1e-3);
    g_last_predict_ms = now;

    // Published so the host sees a solution at a steady rate even with no IMU.
    // sigma_m grows on its own while this is all that is running, which is how
    // the host learns to trust it less without being told.
}

hub::FilterState filter_state()
{
    if (!g_ekf.initialised()) return hub::FilterState::kWaitingGnss;
    // Degraded rather than running when the inertial half is missing: the
    // position is still correct, but it steps once a second and has no heading
    // at a standstill, and a consumer deciding whether to drive autonomously
    // should be told that in one field rather than inferring it.
    if (g_imu_baud == 0 || g_imu_rate.hz() < 1.0) return hub::FilterState::kDegraded;
    return hub::FilterState::kRunning;
}

/*! Hand the current estimate to micro-ROS, and take any command back.
 *
 *  Called from the main loop and never blocks: `spin()` pings with a 100 ms
 *  timeout at most and returns immediately otherwise. A link that blocked here
 *  would delay the e-stop by however long it waited, which is the one thing
 *  this loop may not do. */
void service_uros()
{
    const uint32_t now = millis();

    uros::Sample s;
    s.stamp_ms = now;

    if (g_have_last_imu) {
        s.have_imu = true;
        s.ax = g_last_imu.ax; s.ay = g_last_imu.ay; s.az = g_last_imu.az;
        s.gx = g_last_imu.gx; s.gy = g_last_imu.gy; s.gz = g_last_imu.gz;
        s.qw = g_last_imu.qw; s.qx = g_last_imu.qx;
        s.qy = g_last_imu.qy; s.qz = g_last_imu.qz;
    }

    if (g_gnss_quality > 0) {
        s.have_fix = true;
        s.lat = g_last_fix_lat;
        s.lon = g_last_fix_lon;
        s.alt = g_last_fix_alt;
        s.fix_accuracy_m = g_last_fix_accuracy;
        s.fix_quality = g_gnss_quality;
    }

    if (g_ekf.initialised()) {
        s.have_odom = true;
        s.odom_lat = g_ekf.latitude();
        s.odom_lon = g_ekf.longitude();
        s.speed_mps = g_ekf.speed_ms();
        // The EKF's heading is degrees CLOCKWISE from north; ROS wants radians
        // COUNTER-CLOCKWISE from east. Getting this wrong is a vehicle that
        // turns the right amount in the wrong direction, which looks like a
        // sign error in the controller rather than in the conversion.
        s.heading_rad = (90.0 - g_ekf.heading_deg()) * (M_PI / 180.0);
        s.sigma_m = g_ekf.position_sigma_m();
    }

    g_uros.spin(s, now);

    // A command from ROS 2 feeds the SAME path as one from the ASCII link, so
    // the 300 ms timeout, the e-stop latch and the brake-on-silence behaviour
    // are identical whichever link it arrived on. Two command paths with
    // different safety behaviour would be two vehicles.
    const uros::Command& c = g_uros.command();
    if (c.stamp_ms != g_uros_cmd_stamp) {
        g_uros_cmd_stamp = c.stamp_ms;
        g_cmd.accept_velocity(c.linear_x, c.angular_z, c.stamp_ms);
    }
    // The e-stop is edge-triggered on the MESSAGE, exactly like the velocity
    // above — never on the current value of the field.
    //
    // A level test would read `estop == false` on every pass where the host had
    // simply never published, and would therefore clear the link-timeout latch
    // on the loop straight after the watchdog set it. The watchdog would spend
    // its life asserting and releasing itself, which is worse than not having
    // one, because it would look like it was working.
    if (c.estop_stamp_ms != g_uros_estop_stamp) {
        g_uros_estop_stamp = c.estop_stamp_ms;
        if (c.estop) {
            g_cmd.assert_estop(hub::EstopSource::kHost, "uros");
        } else if (hub::host_may_release(g_cmd.estop_source())) {
            // Without this the vehicle is dead until someone power-cycles it.
            // Over Starlink the link drops for a few hundred ms at satellite
            // handover, which is longer than UGV_CMD_TIMEOUT_MS — so the latch
            // fires in normal operation, and the operator is on a tablet
            // kilometres away with no way to re-arm.
            //
            // It is not a resume: release_estop() leaves the setpoint at zero,
            // so nothing moves until a fresh /cmd_vel arrives.
            g_cmd.release_estop();
            g_uros.event("estop,released,host");
        }
    }

    if (g_uros.take_reset_request()) {
        // The EKF has no reset(); re-initialising at the current fix is what a
        // reset means here, and it is only possible with a fix to re-initialise
        // AT. Refusing loudly beats silently doing nothing.
        if (g_gnss_quality > 0) {
            g_ekf.initialise(g_last_fix_lat, g_last_fix_lon, 0.0, false);
            g_uros.event("uros,odometry-reset");
        } else {
            g_uros.event("uros,odometry-reset-refused,no-fix");
        }
    }
}

void service_status()
{
    const uint32_t now = millis();
    if (now - g_last_status_ms < UGV_STATUS_PERIOD_MS) return;
    g_last_status_ms = now;

    g_imu_rate.expire();
    g_gnss_rate.expire();

    hub::StatusSnapshot s;
    s.imu_hz       = g_imu_rate.hz();
    s.imu_bad      = g_imu.frames_bad();
    s.gnss_hz      = g_gnss_rate.hz();
    s.gnss_quality = g_gnss_quality;
    s.filter       = filter_state();
    s.estop        = g_cmd.estopped();
    s.estop_src    = g_cmd.estop_source();
    s.cmd_age_ms   = g_cmd.cmd_age_ms();
    s.loop_max_ms  = g_loop_max_ms;
    uros::Status u;
    u.imu_hz       = s.imu_hz;
    u.imu_bad      = s.imu_bad;
    u.gnss_hz      = s.gnss_hz;
    u.gnss_quality = s.gnss_quality;
    u.filter       = hub::name_of(s.filter);
    u.estop        = s.estop;
    u.estop_src    = hub::name_of(s.estop_src);
    u.cmd_age_ms   = s.cmd_age_ms;
    u.loop_max_ms  = s.loop_max_ms;
    u.firmware     = UGV_FW_GITHASH;
    g_uros.status(u, millis());
}

}  // namespace

void setup()
{
    Serial.begin(UGV_HOST_BAUD);
    // Bounded: a vehicle must come up whether or not anyone is watching the
    // port. Waiting for a host that will never open it is a board that never
    // starts, which is the failure mode of every "while (!Serial)" ever written.
    const uint32_t deadline = millis() + 3000;
    while (!Serial && millis() < deadline) {}

    g_uros.event("boot,sensor-hub,nucleo-g474re,gnss=usart1,imu=usart3");

    // AFTER the ASCII port, so the boot line has already gone out on the link
    // that needs no agent. If micro-ROS never connects, that line is still the
    // evidence the board booted.
    g_uros.begin(UGV_UROS_BAUD);
    g_uros.event("uros,uart4,pc10-tx,pc11-rx,baud=115200,waiting-agent");

    imu_listen_at(kImuBauds[0]);
    g_probing        = true;
    g_probe_idx      = 0;
    g_probe_until_ms = millis() + kImuProbeMs;

    // Nothing blocks on the GNSS. It is retried from loop(), so a rover that is
    // powered up after the MCU joins on its own — and, more importantly, a rover
    // that never arrives does not stop the IMU stream, the command path or the
    // e-stop from working. Half a working vehicle is worth having.
    g_gnss.begin();
}

void loop()
{
    const uint32_t t0 = micros();

    // No port to drain: commands arrive on /cmd_vel through micro-ROS, and
    // service_uros() below hands them to g_cmd. tick() still runs FIRST, every
    // loop, because rule 1 fires on SILENCE — which by definition delivers
    // nothing to trigger it.
    g_cmd.tick();
    if (g_cmd.take_timeout_event()) {
        g_uros.event("estop,link-timeout,host-stopped-commanding");
    }

    service_probe();
    service_imu();
    maybe_start_probe();

    service_gnss();
    // Drain the IMU AGAIN, immediately. The GNSS poll above can block for tens
    // of milliseconds inside the vendor library, and at 25 Hz that is two or
    // three readings arriving with nobody reading them. The buffer is large
    // enough to hold them (SERIAL_RX_BUFFER_SIZE in common.ini) — this is what
    // takes them out again before the next poll adds more.
    service_imu();

    coast_predict();
    service_uros();
    service_status();

    // `micros()` wraps every ~71 minutes; the subtraction is correct across the
    // wrap because both operands are uint32_t.
    const uint32_t elapsed_us = micros() - t0;
    if (elapsed_us > g_loop_max_us) g_loop_max_us = elapsed_us;

    static uint32_t win_start = 0;
    const uint32_t now_us = micros();
    if (now_us - win_start > 1000000u) {
        // Reported in whole milliseconds, rounded UP: a worst case that rounds
        // down to zero would read as "no latency", and the whole point of this
        // field is that the number is a bound.
        g_loop_max_ms = (g_loop_max_us + 999u) / 1000u;
        g_loop_max_us = 0;
        win_start = now_us;
    }
}
