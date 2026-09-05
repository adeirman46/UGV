/*!
 * @file  main.cpp
 * @brief gnss_rtk — the satellite receiver, alone.
 *
 * One sensor, one wire, one question: is the DFRobot GNSS-RTK rover wired,
 * powered, switched to UART, and seeing satellites? It publishes $UGVGNS and
 * nothing else, so a fault found here has exactly one suspect.
 *
 * That is what this project is for. `sensor_hub` runs the same receiver
 * alongside the IMU and a filter, and when a position looks wrong there it could
 * be any of the three. Bring the receiver up here first, watch it reach a fix,
 * and only then move on — it turns an afternoon of bisection into two minutes.
 *
 *   Rover TX -> PA10 (USART1_RX, Arduino D2)   <- the pair CROSSES
 *   Rover RX -> PA9  (USART1_TX, Arduino D8)
 *   Switch on the rover: UART, not I2C, set BEFORE power is applied.
 *
 *     pio run -t upload && pio device monitor
 *
 * ── Reading the output ───────────────────────────────────────────────────────
 *
 *   $UGVGNS,...,<quality>,...   quality 4 is RTK Fixed — centimetre-level, the
 *                               goal. 5 is Float, 1 is standalone GPS.
 *   $UGVACK,...,event,...       everything that is not a fix: boot, wiring
 *                               diagnoses, each change in fix quality.
 *
 * The two fields to read when the RTK LED stays dark are `corr_age_s` and
 * `base_id`, at the end of every $UGVGNS line:
 *
 *   base_id 0, corr_age 0.0   No correction has EVER arrived. The rover is
 *                             solving alone. Nothing is wrong with the rover or
 *                             the wiring — the base is not broadcasting, or the
 *                             LoRa link is not reaching. This is a base-station
 *                             problem every time.
 *   base_id set, age steady   Corrections are flowing. Quality should climb 1 -> 5 -> 4.
 *   base_id set, age climbing The link WAS working and has dropped out — range,
 *                             or the base lost its own fix.
 *
 * RTK is optional. With no base broadcasting, the rover solves standalone at
 * quality 1 and reports an accuracy that says so.
 */
#include <Arduino.h>

#include "ugv_board/pinout.hpp"
#include "ugv_gnss_rtk/gnss_rtk.hpp"

using namespace ugv;

namespace {

HardwareSerial GnssPort(UGV_GNSS_RX_PIN, UGV_GNSS_TX_PIN);
gnss::RtkRoverUart g_rover(GnssPort, UGV_GNSS_BAUD, UGV_GNSS_USE_RTK != 0);


/* Plain text, for a human, on `pio device monitor`.
 *
 * This firmware is a DIAGNOSTIC: you flash it, take the antenna outside, and
 * watch the satellite count climb. It does not participate in the vehicle's
 * ROS 2 graph — `sensor_hub` is the one that publishes — so printing a wire
 * protocol here would only put a parser between you and the numbers.
 */
void event(const char* text)
{
    Serial.printf("[%8lu] %s\n", static_cast<unsigned long>(millis()), text);
}

void publish(const gnss::Fix& f)
{
    char utc[32];
    if (!gnss::format_utc(f, utc, sizeof(utc))) {
        // Not "1970". A receiver with no time yet has no time, and printing an
        // epoch date invites believing it.
        snprintf(utc, sizeof(utc), "%s", "----------T--:--:--Z");
    }

    Serial.printf("[%8lu] %s  q%u sats %2d  %11.7f %12.7f  alt %7.2f  "
                  "hdop %4.2f  acc %6.2f m",
                  static_cast<unsigned long>(f.stamp_ms), utc,
                  f.quality, f.sats, f.lat_deg, f.lon_deg, f.alt_m,
                  f.hdop, f.accuracy_m);
    if (f.have_speed)  Serial.printf("  %5.2f m/s", f.speed_ms);
    if (f.have_course) Serial.printf("  %5.1f deg", f.course_deg);
    if (f.base_id != 0) {
        Serial.printf("  base %d age %.1fs", f.base_id, f.corr_age_s);
    }
    Serial.println();
}

}  // namespace

void setup()
{
    Serial.begin(UGV_HOST_BAUD);
    // Bounded: the board must come up whether or not anyone is watching the
    // port. `while (!Serial)` unbounded is a board that never starts.
    const uint32_t deadline = millis() + 3000;
    while (!Serial && millis() < deadline) {}

    event("boot,gnss-rtk,nucleo-g474re,usart1,rover=tel0171-lora");

    // Not blocking. Retried from loop(), so a rover powered up after the MCU
    // joins on its own instead of needing the whole vehicle reset.
    g_rover.begin();
}

void loop()
{
    if (!g_rover.ready()) {
        static gnss::Health reported = gnss::Health::kBooting;
        static uint32_t last_report = 0;
        if (!g_rover.begin() && g_rover.health() != reported &&
            millis() - last_report > 1000) {
            reported = g_rover.health();
            last_report = millis();
            char msg[128];
            snprintf(msg, sizeof(msg),
                     "gnss=%s,check=uart-switch|tx-to-pa10|gnd-common|power",
                     gnss::health_name(reported));
            event(msg);
        }
        return;
    }

    gnss::Fix f;
    if (g_rover.poll(f)) {
        publish(f);

        // Say in words what the quality digit means, once per transition, so the
        // monitor shows RTK engaging without anyone decoding the field.
        static uint8_t last_quality = 0xFF;
        if (f.quality != last_quality) {
            last_quality = f.quality;
            char msg[96];
            snprintf(msg, sizeof(msg), "quality=%s,base=%u,sats=%u",
                     gnss::quality_name(f.quality),
                     static_cast<unsigned>(f.base_id),
                     static_cast<unsigned>(f.sats));
            event(msg);
        }
        return;
    }

    // Silence that outlasts the solution rate. Reported every 5 s, with the
    // driver's own diagnosis attached — "no satellites" and "link down" send you
    // to opposite ends of the vehicle.
    static uint32_t last_idle = 0;
    if (g_rover.since_last_fix_ms() > 3000 && millis() - last_idle > 5000) {
        last_idle = millis();
        char msg[128];
        snprintf(msg, sizeof(msg), "idle,no-fix-for=%lus,gnss=%s,accepted=%lu,rejected=%lu",
                 static_cast<unsigned long>(g_rover.since_last_fix_ms() / 1000),
                 gnss::health_name(g_rover.health()),
                 static_cast<unsigned long>(g_rover.accepted()),
                 static_cast<unsigned long>(g_rover.rejected()));
        event(msg);
    }
}
