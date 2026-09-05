/*!
 * @file  messages.hpp
 * @brief Every message in the chassis protocol, as typed values in SI units.
 *
 * Raw bytes in, physical quantities out. Nothing above this file should ever see
 * a scaling factor or an offset — those live in protocol.hpp and are applied
 * exactly once, here.
 *
 * No Arduino, no heap, no exceptions: the same translation unit compiles into
 * the STM32 firmware and into a host test, and `tests/test_ugv_can` drives every
 * decoder with bytes whose meaning is known.
 */
#ifndef UGV_CAN_MESSAGES_HPP
#define UGV_CAN_MESSAGES_HPP

#include <stdint.h>

#include "ugv_can/j1939.hpp"
#include "ugv_can/protocol.hpp"

namespace ugv {
namespace can {

/* ── Battery ──────────────────────────────────────────────────────────────── */

enum FaultLevel : uint8_t
{
    kFaultNone     = 0x00,
    kFaultSevere   = 0x01,  //!< stop immediately
    kFaultNormal   = 0x02,  //!< continue at 50% power
    kFaultAlarm    = 0x03,  //!< display only
};

const char* fault_level_name(uint8_t level);

//! PGN 0x0FF28, 100 ms. The message to look at first.
struct BmsStatus1
{
    bool    charge_cable_connected = false;
    bool    charging = false;
    bool    discharging = false;
    bool    ready = false;
    bool    discharge_contactor_closed = false;
    bool    charge_contactor_closed = false;

    double  soc_percent = 0.0;      //!< 0..100
    //! NEGATIVE while charging — the offset makes that fall out of the encoding
    //! rather than needing a sign bit, which is why it is easy to get backwards.
    double  pack_current_a = 0.0;
    double  pack_voltage_v = 0.0;

    uint8_t fault_level = kFaultNone;
    uint8_t fault_code = 0;

    double  power_w() const { return pack_voltage_v * pack_current_a; }
};

//! PGN 0x0FE28, 100 ms. Cell extremes, and the discharge limit the motor
//! controller is supposed to respect.
struct BmsStatus2
{
    double cell_voltage_max_mv = 0.0;
    double cell_voltage_min_mv = 0.0;
    double cell_temp_max_c = 0.0;
    double cell_temp_min_c = 0.0;
    double discharge_limit_a = 0.0;

    //! Spread between the best and worst cell. The single most useful number
    //! about a pack's health: a growing spread is a cell going bad, long before
    //! any fault code appears.
    double cell_voltage_spread_mv() const
    {
        return cell_voltage_max_mv - cell_voltage_min_mv;
    }
    double cell_temp_spread_c() const { return cell_temp_max_c - cell_temp_min_c; }
};

//! PGN 0x0C800, 500 ms, paged. Four cells per frame.
struct BmsCellVoltages
{
    uint8_t first_cell_index = 0;   //!< 1-based, as the document numbers cells
    double  cell_mv[4] = {0, 0, 0, 0};
    uint8_t count = 0;              //!< always 4; kept explicit for the caller's loop
};

//! PGN 0x0B400, 500 ms, paged. Eight probes per frame.
struct BmsTemperatures
{
    uint8_t first_probe_index = 0;  //!< 1-based
    double  probe_c[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    uint8_t count = 0;
};

//! PGN 0x00600, 1000 ms, BMS -> charger.
struct BmsChargeRequest
{
    double max_charge_voltage_v = 0.0;
    double max_charge_current_a = 0.0;
    //! true = the BMS is asking the charger to STOP (battery protection).
    bool   stop_charging = false;
};

/* ── Charger ──────────────────────────────────────────────────────────────── */

//! PGN 0x0FF50 from SA 0xE5. See note 2 in protocol.hpp about byte order.
struct ChargerFeedback
{
    double output_voltage_v = 0.0;
    double output_current_a = 0.0;

    bool hardware_fault = false;
    bool over_temperature = false;
    bool low_voltage_derate = false;
    bool input_voltage_fault = false;
    bool output_overcurrent = false;
    bool charging = false;
    bool comms_timeout = false;
    bool battery_disconnected = false;

    bool any_fault() const
    {
        return hardware_fault || over_temperature || input_voltage_fault ||
               output_overcurrent || comms_timeout || battery_disconnected;
    }
};

/*! Does this charger frame make physical sense?
 *
 *  Exists because the vendor document specifies this message's byte order twice,
 *  in opposite directions (protocol.hpp, note 2). Byte-swapped, a 60.0 V reading
 *  decodes as 0x0258 -> 0x5802 -> 2252.2 V, which no charger produces. A range
 *  check therefore catches the wrong choice immediately instead of a month
 *  later, and it costs nothing.
 *
 *  @return false if the values are outside anything a 12–130 V charger can do. */
bool charger_feedback_is_plausible(const ChargerFeedback& f);

/* ── Motor controller ─────────────────────────────────────────────────────── */

enum Gear : uint8_t
{
    kGearInvalid = 0,   //!< 00 — neutral, or the controller has no opinion
    kGearForward = 1,   //!< 01
    kGearReverse = 2,   //!< 10
};

enum DriveMode : uint8_t
{
    kModeDefault = 0,
    kModeEconomy = 1,
    kModeHighSpeed = 2,
    kModeReserved = 3,
};

const char* gear_name(uint8_t gear);
const char* drive_mode_name(uint8_t mode);

//! PGN 0x0F560, 50 ms. This is where wheel — here, sprocket — speed comes from.
struct McuStatus1
{
    uint8_t gear = kGearInvalid;
    bool    brake_on = false;
    uint8_t drive_mode = kModeDefault;
    bool    controller_ready = false;
    bool    power_limited = false;
    uint8_t fault_code = 0;

    /*! MOTOR shaft speed, not sprocket speed and not road speed.
     *
     *  Turning it into a track speed needs the gearbox ratio and the sprocket's
     *  pitch diameter — see ugv_track_odometry. The ratio is NOT in the vendor
     *  document and has to be identified on the vehicle; §"Calibration" in
     *  docs/odometry.md is how.
     *
     *  UNSIGNED. Direction comes from `gear`, and a controller in neutral that
     *  is being pushed still reports a positive number. Anything integrating
     *  this must apply the sign itself. */
    double  motor_speed_rpm = 0.0;

    double  odometer_km = 0.0;

    /*! The controller's own road-speed estimate, at 1 kph per bit.
     *
     *  One kph of resolution is 0.28 m/s, which is most of a UGV's working
     *  range — useless for odometry and genuinely useful as a CROSS-CHECK
     *  against the speed derived from motor_speed_rpm. If the two disagree by
     *  more than a couple of kph, the gear ratio is wrong. */
    double  vehicle_speed_kph = 0.0;
};

//! PGN 0x0FA60, 50 ms.
struct McuStatus2
{
    double battery_voltage_v = 0.0;
    double motor_current_a = 0.0;
    double motor_temp_c = 0.0;
    double controller_temp_c = 0.0;

    bool motor_over_temp() const { return motor_temp_c > kMotorTempWarnC; }
    bool controller_over_temp() const { return controller_temp_c > kControllerTempWarnC; }
};

/* ── Multimedia ───────────────────────────────────────────────────────────── */

//! PGN 0x0FF50 from SA 0x28. Shares a PGN with the charger — see protocol.hpp.
struct MultimediaStatus
{
    uint8_t user_mode = kModeDefault;
};

/* ── Decoders ─────────────────────────────────────────────────────────────────
 * Each returns false when the frame is not that message, or is too short. A
 * decoder that filled in what it could from a 3-byte frame would hand back a
 * struct that is partly this message and partly whatever was in memory.
 */
bool decode_bms_status1(const Frame& f, BmsStatus1& out);
bool decode_bms_status2(const Frame& f, BmsStatus2& out);
bool decode_bms_cell_voltages(const Frame& f, BmsCellVoltages& out);
bool decode_bms_temperatures(const Frame& f, BmsTemperatures& out);
bool decode_bms_charge_request(const Frame& f, BmsChargeRequest& out);
bool decode_charger_feedback(const Frame& f, ChargerFeedback& out);
bool decode_mcu_status1(const Frame& f, McuStatus1& out);
bool decode_mcu_status2(const Frame& f, McuStatus2& out);
bool decode_multimedia(const Frame& f, MultimediaStatus& out);

}  // namespace can
}  // namespace ugv

#endif  // UGV_CAN_MESSAGES_HPP
