#include "ugv_gnss_rtk/gnss_rtk.hpp"

#include <DFRobot_RTK_LoRa.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

namespace ugv {
namespace gnss {

namespace {

//! REG_I2C_ID and the device id it must answer with — the same request
//! DFRobot_RTK_LoRa_UART::begin() makes, without begin()'s side effect of
//! re-opening the port.
const uint8_t kRegDeviceId = 50;
const uint8_t kDeviceId    = 0x20;

const double kKnotsToMs = 0.514444;

/*! Field `n` (1-based, after the sentence id) of an NMEA sentence, copied into
 *  `out`. Returns false for a missing or empty field — which is the normal case
 *  for VTG's course before the receiver is moving, not an error. */
bool nmea_field(const char* s, int n, char* out, size_t cap)
{
    if (!s || !out || cap == 0) return false;
    out[0] = '\0';

    const char* p = s;
    for (int i = 0; i < n; ++i) {
        p = strchr(p, ',');
        if (!p) return false;
        ++p;
    }
    size_t k = 0;
    while (*p && *p != ',' && *p != '*' && *p != '\r' && *p != '\n' && k + 1 < cap) {
        out[k++] = *p++;
    }
    out[k] = '\0';
    return k > 0;
}

}  // namespace

const char* quality_name(uint8_t q)
{
    switch (q) {
        case kQualityNone:   return "no-fix";
        case kQualityGps:    return "gps";
        case kQualityDgps:   return "dgps";
        case kQualityPps:    return "pps";
        case kQualityRtkFix: return "rtk-fixed";
        case kQualityRtkFlt: return "rtk-float";
        case kQualityDeadRk: return "dead-reckoning";
        default:             return "unknown";
    }
}

const char* health_name(Health h)
{
    switch (h) {
        case Health::kBooting:      return "booting";
        case Health::kNoDevice:     return "no-device";
        case Health::kNoSatellites: return "no-satellites";
        case Health::kLinkDown:     return "link-down";
        case Health::kOk:           return "ok";
        default:                    return "unknown";
    }
}

bool format_utc(const Fix& f, char* out, size_t cap)
{
    if (out == 0 || cap < 21) return false;
    out[0] = '\0';
    if (!f.have_utc) return false;

    // CLAMPED, not merely given a bigger buffer. The receiver's fields are
    // uint8/uint16 and a corrupted register read can hand over 255 for a month.
    // A month of 255 is not a timestamp, and truncating it into something that
    // looks like one is worse than an obviously-wrong 12.
    const unsigned yr = f.year   > 9999u ? 9999u : f.year;
    const unsigned mo = f.month  > 12u   ? 12u   : f.month;
    const unsigned dy = f.day    > 31u   ? 31u   : f.day;
    const unsigned hr = f.hour   > 23u   ? 23u   : f.hour;
    const unsigned mi = f.minute > 59u   ? 59u   : f.minute;
    const unsigned se = f.second > 59u   ? 59u   : f.second;

    snprintf(out, cap, "%04u-%02u-%02uT%02u:%02u:%02uZ", yr, mo, dy, hr, mi, se);
    return true;
}

double accuracy_for(uint8_t quality, double hdop)
{
    switch (quality) {
        case kQualityRtkFix: return 0.02;
        case kQualityRtkFlt: return 0.50;
        case kQualityDgps:   return 1.00;
        // HDOP is a geometry multiplier, not an error. 2.5 m is the usual
        // single-frequency UERE for this class of receiver; scaling it by HDOP
        // is the standard way to turn "how good is the satellite geometry right
        // now" into a metre figure a filter can weight by.
        case kQualityGps:    return hdop > 0.0 ? hdop * 2.5 : 5.0;
        default:             return 0.0;   // unknown — NOT "perfect"
    }
}

#define RTK (*static_cast<DFRobot_RTK_LoRa_UART*>(impl_))

RtkRoverUart::RtkRoverUart(HardwareSerial& port, uint32_t baud, bool use_lora_rtk)
    : port_(port), baud_(baud), use_lora_rtk_(use_lora_rtk)
{
    impl_ = new DFRobot_RTK_LoRa_UART(&port_, baud_);
}

RtkRoverUart::~RtkRoverUart()
{
    // NOT `delete p`. DFRobot_RTK_LoRa_UART is polymorphic with a non-virtual
    // destructor, which makes a delete-expression through it undefined behaviour
    // by the letter of the standard — even here, where the static type is exact
    // and nothing derives from it. Destroying explicitly and releasing the
    // storage separately is the same machine code without the undefined
    // behaviour, and without a warning suppression that would also hide a real
    // one later.
    if (impl_ != nullptr) {
        auto* p = static_cast<DFRobot_RTK_LoRa_UART*>(impl_);
        p->~DFRobot_RTK_LoRa_UART();
        ::operator delete(p);
        impl_ = nullptr;
    }
}

void RtkRoverUart::drain_rx()
{
    // Trap 3. Stale bytes from a truncated reply offset every read after them,
    // so they are dropped at the top of a cycle, while the bus is idle.
    while (port_.available() > 0) (void)port_.read();
}

bool RtkRoverUart::link_alive()
{
    drain_rx();
    port_.write((uint8_t)0x55);
    port_.write((uint8_t)(kRegDeviceId & 0x7F));
    port_.write((uint8_t)1);
    port_.write((uint8_t)0xAA);

    const uint32_t start = millis();
    while (millis() - start < 200) {
        if (port_.available() > 0) return port_.read() == kDeviceId;
    }
    return false;
}

bool RtkRoverUart::begin()
{
    if (state_ == State::kReady) return true;

    // Re-attempted from loop() rather than spun on, so a rover that is powered
    // up after the MCU joins on its own — and so that a missing rover never
    // blocks the IMU stream, which is the half of the system that still works.
    const uint32_t now = millis();
    if (state_ != State::kInit && now - last_try_ms_ < 1000) return false;
    last_try_ms_ = now;

    if (state_ == State::kInit || state_ == State::kWaitDevice) {
        state_ = State::kWaitDevice;
        // begin() reads the device-id register back, so a failure here is the
        // wiring, the power or the mode switch — never the sky.
        if (!RTK.begin()) {
            health_ = Health::kNoDevice;
            return false;
        }
        if (!use_lora_rtk_) {
            // Standalone. The receiver solves on its own at quality 1, a couple
            // of metres, which is what this vehicle runs on. No correction
            // backend is selected, so nothing can wait for one that is not there.
            state_  = State::kReady;
            health_ = Health::kNoSatellites;   // device is up; a fix is another matter
            return true;
        }

        // The same board ships with a 4G/NTRIP backend. Selecting LoRa is what
        // makes it listen to a base station over the radio.
        RTK.setModule(module_lora);
        lora_deadline_ms_ = millis() + 5000;
        state_ = State::kWaitLora;
        return false;
    }

    if (state_ == State::kWaitLora) {
        if (RTK.getModule() == module_lora) {
            state_  = State::kReady;
            health_ = Health::kNoSatellites;
            return true;
        }
        // BOUNDED. A receiver with no LoRa daughterboard never confirms the
        // mode, and an unbounded wait here is a vehicle that never finishes
        // booting because of a feature nobody was using. Carry on standalone and
        // say so; the fix quality will show whether corrections ever arrive.
        if (static_cast<int32_t>(millis() - lora_deadline_ms_) >= 0) {
            state_  = State::kReady;
            health_ = Health::kNoSatellites;
            lora_failed_ = true;
            return true;
        }
        return false;
    }
    return false;
}

void RtkRoverUart::read_velocity(Fix& out)
{
    // VTG carries course-over-ground and ground speed directly. RMC carries the
    // same two behind a position we already have, so it is only the fallback.
    //
    // Deriving them from consecutive fixes instead would look equivalent and is
    // not: at 1 Hz, differencing two positions each with their own error gives a
    // speed whose noise is the position noise times the rate, and a course that
    // is meaningless at walking pace. The receiver computes these from Doppler,
    // which is a genuinely different and far better measurement.
    char buf[24];

    char* vtg = RTK.getGnssMessage(gnVTG);
    if (vtg && vtg[0]) {
        if (nmea_field(vtg, 1, buf, sizeof(buf))) {         // course true, deg
            out.course_deg  = atof(buf);
            out.have_course = true;
        }
        if (nmea_field(vtg, 5, buf, sizeof(buf))) {         // speed, knots
            out.speed_ms   = atof(buf) * kKnotsToMs;
            out.have_speed = true;
        }
        if (out.have_speed) return;
    }

    char* rmc = RTK.getGnssMessage(gnRMC);
    if (rmc && rmc[0]) {
        if (nmea_field(rmc, 7, buf, sizeof(buf))) {
            out.speed_ms   = atof(buf) * kKnotsToMs;
            out.have_speed = true;
        }
        if (nmea_field(rmc, 8, buf, sizeof(buf))) {
            out.course_deg  = atof(buf);
            out.have_course = true;
        }
    }
}

bool RtkRoverUart::poll(Fix& out)
{
    if (state_ != State::kReady) return false;

    drain_rx();

    if (!RTK.getDataFlush()) {
        // The normal state between two 1 Hz solutions — we poll faster than the
        // receiver solves. Only silence that OUTLASTS the solution rate is worth
        // reporting, and it is `link_alive()` that then says which fault it is.
        if (millis() - last_fix_ms_ > 3000) {
            health_ = link_alive() ? Health::kNoSatellites : Health::kLinkDown;
        }
        return false;
    }

    const sTim_t     utc  = RTK.getUTC();
    const sTim_t     date = RTK.getDate();
    const sLonLat_t  la   = RTK.getLat();
    const sLonLat_t  lo   = RTK.getLon();

    Fix f;
    f.stamp_ms    = millis();
    f.alt_m       = RTK.getAlt();
    f.geoid_sep_m = RTK.getSep();
    f.hdop        = RTK.getHdop();
    f.sats        = RTK.getNumSatUsed();
    f.quality     = RTK.getQuality();
    f.base_id     = RTK.getSiteID();
    f.corr_age_s  = RTK.getDifTime();

    // Trap 1. The library hands back a magnitude and a direction byte and never
    // combines them.
    f.lat_deg = la.latitudeDegree;
    f.lon_deg = lo.lonitudeDegree;
    if (la.latDirection == 'S') f.lat_deg = -f.lat_deg;
    if (lo.lonDirection == 'W') f.lon_deg = -f.lon_deg;

    // Trap 2. Before the first fix those bytes are 0, not 'N'/'S'.
    const bool have_hemisphere =
        (la.latDirection == 'N' || la.latDirection == 'S') &&
        (lo.lonDirection == 'E' || lo.lonDirection == 'W');

    if (f.quality == kQualityNone || !have_hemisphere) {
        ++rejected_;
        health_ = Health::kNoSatellites;
        return false;
    }

    f.accuracy_m = accuracy_for(f.quality, f.hdop);

    f.have_utc = date.year > 2000;
    f.year = date.year; f.month = date.month; f.day = date.date;
    f.hour = utc.hour;  f.minute = utc.minute; f.second = utc.second;

    read_velocity(f);

    out          = f;
    last_fix_ms_ = f.stamp_ms;
    health_      = Health::kOk;
    ++accepted_;
    return true;
}

uint32_t RtkRoverUart::since_last_fix_ms() const
{
    // Before the first fix this is uptime, which is the honest answer to "how
    // long has it been since a fix" when there has never been one.
    return millis() - last_fix_ms_;
}

#undef RTK

}  // namespace gnss
}  // namespace ugv
