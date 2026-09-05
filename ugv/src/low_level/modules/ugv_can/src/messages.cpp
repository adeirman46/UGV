#include "ugv_can/messages.hpp"

namespace ugv {
namespace can {

namespace {

//! Intel byte order: BYTE1 is the LOW byte. Stated once in the vendor document
//! as the global fill format, and applied here to every 16-bit field so that a
//! single helper is the only place it could be wrong.
inline uint16_t u16_le(const uint8_t* d, int low_index_1based)
{
    const int i = low_index_1based - 1;
    return static_cast<uint16_t>(d[i]) |
           (static_cast<uint16_t>(d[i + 1]) << 8);
}

//! Bit numbering in the vendor tables is 1..8, LSB first. Everything here uses
//! their numbering so a table and the code can be read side by side.
inline bool bit(uint8_t byte, int bit_1based)
{
    return (byte >> (bit_1based - 1)) & 0x01u;
}

//! A 2-bit field, again in the document's 1-based numbering.
inline uint8_t bits2(uint8_t byte, int low_bit_1based)
{
    return static_cast<uint8_t>((byte >> (low_bit_1based - 1)) & 0x03u);
}

/*! Match a PAGED message: one whose PF walks a range, one page per frame.
 *
 *  These cannot be matched against a single PGN, because PF is PART of the PGN —
 *  page 0 is PGN 0x0C800 and page 3 is 0x0CB00. Matching one constant accepts
 *  only page 0, which silently drops every cell past the fourth and every probe
 *  past the eighth: a 48-cell pack would report four cells and nothing would say
 *  the rest were missing.
 *
 *  @return the page index, or -1 when this frame is not the paged message. */
inline int paged_page(const Frame& f, uint8_t pf_base, uint8_t pf_max,
                      uint8_t sa, uint8_t min_dlc)
{
    if (f.dlc < min_dlc) return -1;
    const Id id = decode_id(f.id);
    if (id.sa != sa) return -1;
    if (id.pf < pf_base || id.pf > pf_max) return -1;
    // PDU1 for this whole range, so PS is a real destination; it is not checked,
    // because a pack addressed to the display is the same message as one
    // addressed to us.
    return static_cast<int>(id.pf - pf_base);
}

inline bool from(const Frame& f, uint32_t pgn, uint8_t sa, uint8_t min_dlc)
{
    if (f.dlc < min_dlc) return false;
    const Id id = decode_id(f.id);
    if (id.pgn != pgn) return false;
    // sa 0 means "any sender". Used for the motor controller, where this vehicle
    // may have two at addresses the document does not list.
    return sa == 0 || id.sa == sa;
}

}  // namespace

const char* address_name(uint8_t sa)
{
    switch (sa) {
        case kAddrBms:       return "BMS";
        case kAddrMcu:       return "MCU";
        case kAddrDisplay:   return "DPLY";
        case kAddrMmc:       return "MMC";
        case kAddrCharger:   return "CCS";
        case kAddrBroadcast: return "BCA";
        case kAddrGlobal:    return "GLOBAL";
        default:             return "unknown";
    }
}

const char* fault_level_name(uint8_t level)
{
    switch (level) {
        case kFaultNone:   return "none";
        case kFaultSevere: return "SEVERE-stop-now";
        case kFaultNormal: return "fault-50pct-power";
        case kFaultAlarm:  return "alarm";
        default:           return "unknown";
    }
}

const char* gear_name(uint8_t gear)
{
    switch (gear) {
        case kGearInvalid: return "neutral";
        case kGearForward: return "forward";
        case kGearReverse: return "reverse";
        default:           return "unknown";
    }
}

const char* drive_mode_name(uint8_t mode)
{
    switch (mode) {
        case kModeDefault:   return "default";
        case kModeEconomy:   return "eco";
        case kModeHighSpeed: return "sport";
        default:             return "reserved";
    }
}

/* ── Battery ──────────────────────────────────────────────────────────────── */

bool decode_bms_status1(const Frame& f, BmsStatus1& out)
{
    if (!from(f, kPgnBmsStatus1, kAddrBms, 8)) return false;
    const uint8_t* d = f.data;

    out.charge_cable_connected      = bit(d[0], 1);
    out.charging                    = bit(d[0], 2);
    out.discharging                 = bit(d[0], 3);
    out.ready                       = bit(d[0], 4);
    out.discharge_contactor_closed  = bit(d[0], 5);
    out.charge_contactor_closed     = bit(d[0], 6);

    out.soc_percent = d[1] * kSocPercentPerBit;

    // The offset is what makes charging negative. Applying it as a subtraction
    // of 5000 RAW counts before scaling, or as -500 A after, gives the same
    // answer; done after scaling because that is the unit the offset is
    // documented in.
    out.pack_current_a = u16_le(d, 3) * kPackCurrentAPerBit + kPackCurrentOffsetA;
    out.pack_voltage_v = u16_le(d, 5) * kPackVoltageVPerBit;

    out.fault_level = d[6];
    out.fault_code  = d[7];
    return true;
}

bool decode_bms_status2(const Frame& f, BmsStatus2& out)
{
    if (!from(f, kPgnBmsStatus2, kAddrBms, 8)) return false;
    const uint8_t* d = f.data;

    out.cell_voltage_max_mv = u16_le(d, 1) * kCellVoltageMvPerBit;
    out.cell_voltage_min_mv = u16_le(d, 3) * kCellVoltageMvPerBit;
    out.cell_temp_max_c     = d[4] * kTemperatureCPerBit + kTemperatureOffsetC;
    out.cell_temp_min_c     = d[5] * kTemperatureCPerBit + kTemperatureOffsetC;
    out.discharge_limit_a   = u16_le(d, 7) * kDischargeLimitAPerBit;
    return true;
}

bool decode_bms_cell_voltages(const Frame& f, BmsCellVoltages& out)
{
    const int page = paged_page(f, kCellVoltagePfBase, kCellVoltagePfMax, kAddrBms, 8);
    if (page < 0) return false;

    out.first_cell_index = static_cast<uint8_t>(page * 4 + 1);
    out.count = 4;
    for (int i = 0; i < 4; ++i) {
        out.cell_mv[i] = u16_le(f.data, 1 + i * 2) * kCellVoltageMvPerBit;
    }
    return true;
}

bool decode_bms_temperatures(const Frame& f, BmsTemperatures& out)
{
    const int page = paged_page(f, kTemperaturePfBase, kTemperaturePfMax, kAddrBms, 8);
    if (page < 0) return false;

    out.first_probe_index = static_cast<uint8_t>(page * 8 + 1);
    out.count = 8;
    for (int i = 0; i < 8; ++i) {
        out.probe_c[i] = f.data[i] * kTemperatureCPerBit + kTemperatureOffsetC;
    }
    return true;
}

bool decode_bms_charge_request(const Frame& f, BmsChargeRequest& out)
{
    if (!from(f, kPgnBmsChargeReq, kAddrBms, 5)) return false;
    const uint8_t* d = f.data;

    out.max_charge_voltage_v = u16_le(d, 1) * kChargeVoltageVPerBit;
    out.max_charge_current_a = u16_le(d, 3) * kChargeCurrentAPerBit;
    // Bit 1: 0 = the charger has started charging, 1 = battery protection, stop.
    out.stop_charging = bit(d[4], 1);
    return true;
}

/* ── Charger ──────────────────────────────────────────────────────────────── */

bool decode_charger_feedback(const Frame& f, ChargerFeedback& out)
{
    // SA is what separates this from the multimedia message on the same PGN.
    if (!from(f, kPgnShared0FF50, kAddrCharger, 5)) return false;
    const uint8_t* d = f.data;

    out.output_voltage_v = u16_le(d, 1) * kChargeVoltageVPerBit;
    out.output_current_a = u16_le(d, 3) * kChargeCurrentAPerBit;

    out.hardware_fault       = bit(d[4], 1);
    out.over_temperature     = bit(d[4], 2);
    out.low_voltage_derate   = bit(d[4], 3);
    out.input_voltage_fault  = bit(d[4], 4);
    out.output_overcurrent   = bit(d[4], 5);
    out.charging             = bit(d[4], 6);
    out.comms_timeout        = bit(d[4], 7);
    out.battery_disconnected = bit(d[4], 8);
    return true;
}

bool charger_feedback_is_plausible(const ChargerFeedback& f)
{
    // Generous, because the point is to catch a byte-order error — which is
    // wrong by a factor of hundreds — not to police a charger's specification.
    if (f.output_voltage_v < 0.0 || f.output_voltage_v > 200.0) return false;
    if (f.output_current_a < 0.0 || f.output_current_a > 200.0) return false;
    return true;
}

/* ── Motor controller ─────────────────────────────────────────────────────── */

bool decode_mcu_status1(const Frame& f, McuStatus1& out)
{
    // sa 0: accept ANY source. This vehicle has two motors and the document
    // describes one controller; if the second answers from another address, its
    // frames decode here rather than being silently dropped. Decoder keeps them
    // apart by source address.
    if (!from(f, kPgnMcuStatus1, 0, 8)) return false;
    const uint8_t* d = f.data;

    out.gear             = bits2(d[0], 1);
    out.brake_on         = bit(d[0], 3);
    out.drive_mode       = bits2(d[0], 4);
    out.controller_ready = bit(d[0], 6);
    out.power_limited    = bit(d[0], 7);
    out.fault_code       = d[1];

    out.motor_speed_rpm    = u16_le(d, 3) * kMotorSpeedRpmPerBit;
    out.odometer_km        = u16_le(d, 5) * kOdometerKmPerBit;
    out.vehicle_speed_kph  = d[6] * kVehicleSpeedKphPerBit;
    return true;
}

bool decode_mcu_status2(const Frame& f, McuStatus2& out)
{
    if (!from(f, kPgnMcuStatus2, 0, 8)) return false;
    const uint8_t* d = f.data;

    out.battery_voltage_v = u16_le(d, 1) * kBatteryVoltageVPerBit;
    out.motor_current_a   = u16_le(d, 3) * kMotorCurrentAPerBit;
    out.motor_temp_c      = u16_le(d, 5) * kMotorTempCPerBit;
    out.controller_temp_c = u16_le(d, 7) * kControllerTempCPerBit;
    return true;
}

/* ── Multimedia ───────────────────────────────────────────────────────────── */

bool decode_multimedia(const Frame& f, MultimediaStatus& out)
{
    // 0x28, per the identifier the vehicle actually transmits — NOT the 0x38 the
    // node table assigns to MMC. See note 3 in protocol.hpp.
    if (!from(f, kPgnShared0FF50, kAddrDisplay, 1)) return false;
    out.user_mode = bits2(f.data[0], 1);
    return true;
}

}  // namespace can
}  // namespace ugv
