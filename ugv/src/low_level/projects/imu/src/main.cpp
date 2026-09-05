/*!
 * @file  main.cpp
 * @brief imu — the inertial module, alone.
 *
 * One sensor, one wire, one question: is the Yahboom MRA02 wired, powered,
 * decoding, and reporting an attitude that matches reality? It prints one
 * and nothing else.
 *
 * The check this project exists for takes ten seconds and needs no software:
 * flash it, open the monitor, and TURN THE MODULE IN YOUR HAND. The quaternion
 * must follow. If it does, the wiring, the baud rate, the framing, the scale
 * factors and the module's internal fusion are all correct — which is exactly
 * what has to be true before the IMU is worth fusing with anything.
 *
 *   MRA02 TX -> PB11 (USART3_RX, Morpho CN10)   <- the pair CROSSES
 *   MRA02 RX -> PB10 (USART3_TX, Arduino D6)    (optional — never used)
 *
 *     pio run -t upload && pio device monitor
 *
 * ── Two things this project checks that sensor_hub cannot ────────────────────
 *
 * `$UGVACK,...,event,rate=25.0hz,...` is MEASURED. On factory settings the MRA02
 * streams at 25 Hz; a rate that reads lower is dropped frames, and the `bad=`
 * count says whether they are being corrupted or simply not arriving.
 *
 * `gravity=9.81` is the accelerometer's own sanity check. At rest the vector
 * length must be one g, and it is reported every second because a length that is
 * not 9.81 means the scale factor is wrong — which is invisible in every other
 * reading, and which silently scales every acceleration the filter integrates.
 *
 * ── Baud discovery ───────────────────────────────────────────────────────────
 *
 * A module at the wrong baud is NOT silent: it delivers a steady stream of bytes
 * that never decode. So the test is "do whole checksummed frames arrive", and
 * the sweep runs automatically when none do. `bytes=0` is a different fault
 * entirely — power, ground, or the pair not crossed — and is reported as such.
 */
#include <Arduino.h>
#include <math.h>

#include "ugv_board/pinout.hpp"
#include "ugv_imu_mra02/imu_mra02.hpp"
#include "ugv_imu_mra02/imu_transform.hpp"

#include <math.h>

using namespace ugv;

namespace {

HardwareSerial ImuPort(UGV_IMU_RX_PIN, UGV_IMU_TX_PIN);
imu::Mra02Decoder g_dec;


// Candidate rates, factory first. A sweep only starts when nothing decodes.
const uint32_t kBauds[] = { UGV_IMU_BAUD, 115200, 9600, 921600, 57600, 38400, 19200 };
const size_t   kBaudN   = sizeof(kBauds) / sizeof(kBauds[0]);
const uint32_t kProbeMs = 400;
const uint32_t kSilentMs = 400;

bool     g_probing = true;
size_t   g_probe_idx = 0;
uint32_t g_probe_until = 0;
uint32_t g_baud = 0;
uint32_t g_bytes = 0;
uint32_t g_last_sample_ms = 0;

uint32_t g_count = 0;
uint32_t g_window_start = 0;
double   g_hz = 0.0;
double   g_gravity = 0.0;

/*! Peak |gyro| seen in the last window, in degrees per second.
 *
 *  Reported because a gyro that reads EXACTLY zero at rest is ambiguous, and the
 *  ambiguity is expensive: this module runs its own fusion and may already have
 *  removed the zero-rate bias, in which case zero at rest is correct — or the
 *  channel is not being decoded at all, in which case the heading will drift
 *  away and nothing else will say so.
 *
 *  A peak rather than an instantaneous value, so the answer survives a single
 *  status line: turn the module by hand and this must rise. Under 1 deg/s while
 *  you are visibly rotating it means the channel is dead. */
double   g_gyro_peak_dps = 0.0;
double   g_gyro_window_peak = 0.0;

/* Plain text, for a human, on `pio device monitor`.
 *
 * This firmware is a DIAGNOSTIC: you flash it, pick the module up, and watch.
 * It does not participate in the vehicle's ROS 2 graph and does not need to —
 * `sensor_hub` is the one that publishes. Printing a wire protocol here would
 * only mean a parser stands between you and the numbers you are trying to
 * read. */
void event(const char* text)
{
    Serial.printf("[%8lu] %s\n", static_cast<unsigned long>(millis()), text);
}

void publish(const imu::ImuSample& s)
{
    Serial.printf("[%8lu] a %7.3f %7.3f %7.3f  |a| %5.2f   "
                  "g %7.2f %7.2f %7.2f",
                  static_cast<unsigned long>(s.stamp_ms),
                  s.ax, s.ay, s.az,
                  sqrt(s.ax * s.ax + s.ay * s.ay + s.az * s.az),
                  s.gx * 57.2957795, s.gy * 57.2957795, s.gz * 57.2957795);
    if (s.has_quat) {
        Serial.printf("   q %6.3f %6.3f %6.3f %6.3f", s.qw, s.qx, s.qy, s.qz);
    } else {
        // Absent, not identity. An identity quaternion is a claim that the
        // module is level — a measurement nobody made.
        Serial.print("   q (none)");
    }
    Serial.println();
}

void listen_at(uint32_t baud)
{
    ImuPort.end();
    ImuPort.begin(baud);
    g_dec.reset();
}

void service_probe()
{
    if (!g_probing) return;

    if (g_dec.frames_ok() >= 2) {          // two clean frames: this is the rate
        g_probing = false;
        g_baud = kBauds[g_probe_idx];
        char msg[64];
        snprintf(msg, sizeof(msg), "imu-ok,mra02,baud=%lu",
                 static_cast<unsigned long>(g_baud));
        event(msg);
        return;
    }

    if (static_cast<int32_t>(millis() - g_probe_until) < 0) return;

    if (++g_probe_idx < kBaudN) {
        listen_at(kBauds[g_probe_idx]);
        g_probe_until = millis() + kProbeMs;
        return;
    }

    g_probing = false;
    g_baud = 0;
    char msg[160];
    if (g_bytes == 0) {
        snprintf(msg, sizeof(msg),
                 "imu-silent,bytes=0,rx=pb11,check=tx-to-pb11|gnd-common|power");
    } else {
        snprintf(msg, sizeof(msg),
                 "imu-undecoded,bytes=%lu,frames-bad=%lu,check=not-an-mra02|framing",
                 static_cast<unsigned long>(g_bytes),
                 static_cast<unsigned long>(g_dec.frames_bad()));
    }
    event(msg);
    g_probe_idx = 0;
    listen_at(kBauds[0]);                  // park at the factory rate, keep listening
}

}  // namespace

void setup()
{
    Serial.begin(UGV_HOST_BAUD);
    const uint32_t deadline = millis() + 3000;
    while (!Serial && millis() < deadline) {}

    event("boot,imu,nucleo-g474re,usart3,module=yahboom-mra02");

    listen_at(kBauds[0]);
    g_probe_until = millis() + kProbeMs;
    g_window_start = millis();
}

void loop()
{
    uint8_t buf[128];
    while (ImuPort.available() > 0) {
        size_t n = 0;
        while (ImuPort.available() > 0 && n < sizeof(buf)) {
            buf[n++] = static_cast<uint8_t>(ImuPort.read());
        }
        g_bytes += n;
        g_dec.feed(buf, n);
    }

    service_probe();

    imu::ImuSample s;
    while (g_dec.pop(s)) {
        publish(s);
        ++g_count;
        g_last_sample_ms = millis();
        if (s.has_accel) {
            g_gravity = sqrt(s.ax * s.ax + s.ay * s.ay + s.az * s.az);
        }
        if (s.has_gyro) {
            const double mag_dps =
                sqrt(s.gx * s.gx + s.gy * s.gy + s.gz * s.gz) * 57.29577951;
            if (mag_dps > g_gyro_window_peak) g_gyro_window_peak = mag_dps;
        }
    }

    // Restart the sweep if the module goes quiet after having worked.
    if (!g_probing && g_baud != 0 && g_last_sample_ms != 0 &&
        millis() - g_last_sample_ms > kSilentMs * 4) {
        char msg[64];
        snprintf(msg, sizeof(msg), "imu-lost,after=%lums",
                 static_cast<unsigned long>(millis() - g_last_sample_ms));
        event(msg);
        g_baud = 0;
        g_bytes = 0;
        g_probing = true;
        g_probe_idx = 0;
        listen_at(kBauds[0]);
        g_probe_until = millis() + kProbeMs;
    }

    // Health, once a second. Both numbers are measured rather than configured:
    // an assumed rate makes the one line that would say "this is wrong" say
    // whatever the constant said instead.
    const uint32_t now = millis();
    if (now - g_window_start >= 1000) {
        g_hz = static_cast<double>(g_count) * 1000.0 / static_cast<double>(now - g_window_start);
        g_count = 0;
        g_window_start = now;
        g_gyro_peak_dps = g_gyro_window_peak;
        g_gyro_window_peak = 0.0;

        // The one combination worth naming: the accelerometer is reading a full
        // g, so frame 0x04 IS being decoded — and the gyro in the SAME frame has
        // never once moved. Either the module is perfectly still, or the gyro
        // half of that frame is not what we think it is.
        static bool gyro_ever_moved = false;
        static uint32_t gyro_check_ms = 0;
        if (g_gyro_peak_dps > 1.0) gyro_ever_moved = true;
        if (!gyro_ever_moved && g_gravity > 9.0 && now > 20000 &&
            now - gyro_check_ms > 20000) {
            gyro_check_ms = now;
            event("gyro-never-moved,accel-ok,rotate-the-module-by-hand;"
                  "if-gyro-peak-stays-0-the-channel-is-not-decoded");
        }

        char msg[192];
        // `gravity` must read 9.81 at rest. Anything else is a scale-factor
        // error, which is invisible in every other reading and silently scales
        // every acceleration a filter downstream will integrate.
        snprintf(msg, sizeof(msg),
                 "rate=%d.%01dhz,baud=%lu,bytes=%lu,frames=%lu,bad=%lu,"
                 "gravity=%d.%02d,gyro-peak=%d.%02ddps",
                 static_cast<int>(g_hz), static_cast<int>(g_hz * 10) % 10,
                 static_cast<unsigned long>(g_baud),
                 static_cast<unsigned long>(g_bytes),
                 static_cast<unsigned long>(g_dec.frames_ok()),
                 static_cast<unsigned long>(g_dec.frames_bad()),
                 static_cast<int>(g_gravity),
                 static_cast<int>(g_gravity * 100) % 100,
                 static_cast<int>(g_gyro_peak_dps),
                 static_cast<int>(g_gyro_peak_dps * 100) % 100);
        event(msg);
    }
}
