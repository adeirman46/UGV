/*!
 * @file  gnss_rtk.hpp
 * @brief DFRobot GNSS-RTK rover (TEL0171-LoRa / Quectel LC29HDA) over UART.
 *
 * Wraps DFRobot_RTK_LoRa_UART so that the four traps below are handled in ONE
 * place instead of in every application that reads a position. All four are
 * silent — each produces a plausible coordinate rather than an error — which is
 * exactly why they belong behind an interface rather than in a checklist:
 *
 *   1. The library never applies the hemisphere. `getLat()` fills in the
 *      magnitude and hands you `latDirection` separately, so a raw read puts
 *      every fix in the northern and eastern hemispheres. Bandung at 6.9 S then
 *      reads as a coordinate in Malaysia — plausible enough that a map draws it.
 *
 *   2. Before the first fix the direction bytes are 0, not 'N'/'S', and the
 *      degree fields are zero. Publishing that puts the vehicle in the Gulf of
 *      Guinea, at a location that is a perfectly well-formed lat/lon.
 *
 *   3. A truncated register reply desynchronises every read after it. The
 *      library waits 200 ms for exactly `len` bytes and then gives up, leaving
 *      whatever did arrive in the buffer — so the next read is offset and
 *      returns a wrong-but-plausible position from then on. The library's own
 *      `flush()` does not help: on Arduino that drains the TRANSMIT buffer.
 *
 *   4. "No fix" and "no link" are indistinguishable through the register
 *      interface — a timed-out read and a register that says "no new data" both
 *      come back as zero. `link_alive()` asks for the device-ID register
 *      instead, which only answers if something is framing correctly, and that
 *      separates "check the antenna" from "check the power and the wires".
 *
 * ── Why UART here, when the kit prefers I2C ──────────────────────────────────
 *
 * The rover speaks the same register protocol on either transport, but only I2C
 * relays `$PAIR` configuration through to the LC29H — so on UART the solution
 * rate cannot be commanded and the receiver stays at its 1 Hz default.
 *
 * That costs this vehicle nothing, and the reason is worth stating rather than
 * assuming: the kit does not sustain 10 Hz without an RTK base anyway (the 10 Hz
 * I2C build asks for 100 ms and still measures 1.0 Hz), and position between
 * fixes is the inertial filter's job here, not the receiver's. So UART gives up
 * a rate this hardware was not going to deliver, and buys a free I2C bus and one
 * uniform transport for every sensor on the board.
 *
 * If an RTK base is later standing and >1 Hz genuinely helps, that is an I2C
 * change — see docs/hardware.md. Nothing above this interface changes with it.
 */
#ifndef UGV_GNSS_RTK_HPP
#define UGV_GNSS_RTK_HPP

#include <Arduino.h>
#include <stdint.h>
#include <stddef.h>

namespace ugv {
namespace gnss {

//! GGA quality digit, straight from the receiver.
enum Quality : uint8_t
{
    kQualityNone   = 0,
    kQualityGps    = 1,
    kQualityDgps   = 2,
    kQualityPps    = 3,
    kQualityRtkFix = 4,   //!< centimetre — the one to wait for
    kQualityRtkFlt = 5,   //!< decimetre — corrections arriving, not converged
    kQualityDeadRk = 6,
};

const char* quality_name(uint8_t q);

/*! A nominal horizontal 1-sigma for each quality class.
 *
 *  The receiver reports no covariance, so this is the accuracy the quality digit
 *  STANDS FOR, not a measurement. It exists because a filter downstream has to
 *  weight the fix by something, and a standalone fix and an RTK-fixed one must
 *  not pull equally hard. Returns 0 for "unknown", which callers must not treat
 *  as "perfect". */
double accuracy_for(uint8_t quality, double hdop);

struct Fix
{
    uint32_t stamp_ms = 0;         //!< MCU uptime when the fix was read

    uint16_t year = 0;
    uint8_t  month = 0, day = 0, hour = 0, minute = 0, second = 0;
    bool     have_utc = false;

    double   lat_deg = 0.0;        //!< signed, + north — hemisphere APPLIED
    double   lon_deg = 0.0;        //!< signed, + east
    double   alt_m = 0.0;
    double   geoid_sep_m = 0.0;

    uint8_t  quality = kQualityNone;
    uint8_t  sats = 0;
    double   hdop = 0.0;
    double   accuracy_m = 0.0;

    //! Ground speed and course over ground, from the receiver's own VTG (or RMC)
    //! sentence. Absent until the receiver has enough motion to report them — a
    //! stationary receiver's course wanders over the whole circle, so it is
    //! withheld rather than published as a heading nothing should believe.
    double   speed_ms = 0.0;
    double   course_deg = 0.0;
    bool     have_speed = false;
    bool     have_course = false;

    double   corr_age_s = 0.0;     //!< age of the RTK correction
    uint16_t base_id = 0;          //!< 0 = no correction has EVER arrived
};

/*!
 * @brief Format a Fix's UTC as ISO 8601, into a caller-owned buffer.
 *
 * @param cap must be at least 21. 32 is safe for anything.
 * @return false when the fix carries no valid time, in which case `out` is an
 *         empty string and the field should be published as ABSENT, not as a
 *         zero date.
 *
 * Here rather than in each firmware because it was written twice — once in
 * sensor_hub and once in gnss_rtk — and only one of the two clamped the fields.
 * The receiver's month is a uint8 that a corrupted register read can return as
 * 255, and the unclamped copy failed to build under -Werror with a
 * format-truncation warning, which is the good outcome. The bad outcome is the
 * one where it fits: a timestamp that LOOKS valid and is not.
 */
bool format_utc(const struct Fix& f, char* out, size_t cap);

/*! Every failure this driver distinguishes. Each maps to a different physical
 *  action, which is the only reason to have more than one of them. */
enum class Health : uint8_t
{
    kBooting,
    kNoDevice,     //!< nothing answers the ID register: power, wires, mode switch
    kNoSatellites, //!< link up, receiver has no fix: antenna or sky view
    kLinkDown,     //!< it worked and stopped: power or a wire came out
    kOk,
};

const char* health_name(Health h);

class RtkRoverUart
{
public:
    /*!
     * @param port  a UART with the rover's TX on the MCU's RX (the pair CROSSES).
     * @param baud  115200 from the factory.
     * @param use_lora_rtk  select the LoRa correction backend.
     *
     * ── use_lora_rtk defaults to FALSE, and that is the right default ────────
     *
     * The receiver solves perfectly well on its own. Standalone it reports
     * quality 1 at a couple of metres, which is enough to drive to a waypoint,
     * enough to come home, and enough for the filter — which weights every fix
     * by the accuracy the quality digit stands for, so nothing above this
     * interface changes when RTK does or does not arrive.
     *
     * Asking for LoRa when no base station exists costs something real: the
     * driver waits for the module to confirm the mode, and a receiver with no
     * LoRa daughterboard never does. That is a bring-up that hangs on a feature
     * nobody was using.
     *
     * Turn it on when a base station is actually standing. Then quality climbs
     * 1 -> 5 -> 4 and the same fix simply pulls harder on the filter.
     */
    RtkRoverUart(HardwareSerial& port, uint32_t baud, bool use_lora_rtk = false);
    ~RtkRoverUart();

    /*! Opens the port, verifies the device answers, and selects the LoRa
     *  correction backend (the same board is also sold with a 4G/NTRIP one).
     *  Non-blocking and idempotent: call it from loop() until it returns true,
     *  so a rover powered up after the MCU still joins instead of requiring a
     *  reset of the whole vehicle. */
    bool begin();

    bool ready() const { return state_ == State::kReady; }

    /*! Polls for one new solution.
     *  @return true only when `out` holds a fix that passed every check above. */
    bool poll(Fix& out);

    Health health() const { return health_; }

    //! Milliseconds since the last fix `poll()` returned true for.
    uint32_t since_last_fix_ms() const;

    //! Fixes accepted, and solutions rejected for failing a validity check.
    uint32_t accepted() const { return accepted_; }
    uint32_t rejected() const { return rejected_; }

    /*! Is anything framing correctly on the far end? Costs up to 200 ms, so it
     *  is for diagnosing silence, not for the hot path. */
    bool link_alive();

    //! True when LoRa was asked for and the module never confirmed it. The
    //! receiver is still working, standalone.
    bool lora_unavailable() const { return lora_failed_; }

private:
    enum class State : uint8_t { kInit, kWaitDevice, kWaitLora, kReady };

    void drain_rx();
    void read_velocity(Fix& out);

    HardwareSerial& port_;
    uint32_t        baud_;
    bool            use_lora_rtk_;

    State    state_       = State::kInit;
    Health   health_      = Health::kBooting;
    uint32_t last_fix_ms_ = 0;
    uint32_t last_try_ms_ = 0;
    uint32_t lora_deadline_ms_ = 0;
    uint32_t accepted_    = 0;
    uint32_t rejected_    = 0;

    bool     lora_failed_ = false;

    void* impl_ = nullptr;   //!< DFRobot_RTK_LoRa_UART, kept out of this header
};

}  // namespace gnss
}  // namespace ugv

#endif  // UGV_GNSS_RTK_HPP
