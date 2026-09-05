/*!
 * @file  protocol.hpp
 * @brief The chassis CAN protocol, transcribed.
 *
 * Source: docs/reference/can-communication-protocol.pdf. That PDF is the
 * authority; where this file and it disagree, this file has a bug.
 *
 *   Bus         250 kbps, CAN 2.0B, 29-bit identifiers
 *   Byte order  Intel (little-endian): BYTE1 is the LOW byte of a 16-bit value
 *   Termination 120 ohm at both ends, on the MCU and the instrument
 *
 * ── Three things in the vendor document that will bite ──────────────────────
 *
 * 1. TWO MESSAGES SHARE A PGN. `0x18FF5028` (multimedia) and `0x18FF50E5`
 *    (charger feedback) both decode to PGN 0x0FF50 — they differ only in source
 *    address. A decoder that dispatches on PGN alone will feed charger voltages
 *    into the user-mode field and never notice. Everything here keys on
 *    (PGN, SA).
 *
 * 2. THE CHARGER FEEDBACK MESSAGE IS DOCUMENTED TWICE, WITH OPPOSITE BYTE
 *    ORDER. Section 1.7 lists BYTE1 as the HIGH byte of output voltage; section
 *    5, the same 0x18FF50E5, lists BYTE1 as the LOW byte. They cannot both be
 *    right. This file follows section 5 and the document's own global "Fill
 *    Format: Intel", i.e. little-endian — and `charger_feedback_is_plausible()`
 *    exists to catch it if that choice is wrong on your vehicle.
 *
 * 3. THE MULTIMEDIA MESSAGE'S SOURCE ADDRESS DOES NOT MATCH ITS NODE TABLE.
 *    MMC is listed at 56 (0x38), but the ID `0x18FF5028` carries SA 0x28, which
 *    the same table assigns to the display. Decoded by ID as the vehicle
 *    actually transmits it, not by what the table says it should be.
 *
 * ── And one about this vehicle in particular ────────────────────────────────
 *
 * The document describes ONE motor controller at address 239 (0xEF). This
 * vehicle is tracked and has TWO motors (see the wiring diagram: left and right
 * throttle/direction lines into a shared Motor Board). Either the controllers
 * use different source addresses, or only an aggregate is published. Which one
 * is a question for the live bus, not for the document — `ugv_can::Decoder`
 * keeps motor state PER SOURCE ADDRESS so that both cases work without a change,
 * and `can_listener` prints every address it has heard from.
 */
#ifndef UGV_CAN_PROTOCOL_HPP
#define UGV_CAN_PROTOCOL_HPP

#include <stdint.h>

namespace ugv {
namespace can {

//! 250 kbps. Not negotiable — every node on this bus is fixed at it.
const uint32_t kBitrate = 250000;

/* ── Node addresses ────────────────────────────────────────────────────────
 * From the node table. `kAddrGlobal` is J1939's broadcast address and is what
 * Id::destination() reports for a PDU2 message.
 */
enum Address : uint8_t
{
    kAddrBms     = 0xF4,   //!< 244  Battery Management System
    kAddrMcu     = 0xEF,   //!< 239  Machine/motor controller
    kAddrDisplay = 0x28,   //!<  40  Instrument display
    kAddrMmc     = 0x38,   //!<  56  Multimedia controller (see note 3 above)
    kAddrCharger = 0xE5,   //!< 229  On-board charger
    kAddrBroadcast = 0x50, //!<  80  The document's own "broadcast address"
    kAddrGlobal  = 0xFF,   //!< 255  J1939 global address
};

const char* address_name(uint8_t sa);

/* ── Parameter group numbers ───────────────────────────────────────────────
 * Computed from the documented identifiers; see the table in
 * tests/test_ugv_can, which asserts each one against the ID it came from so a
 * transcription slip cannot survive.
 */
enum Pgn : uint32_t
{
    kPgnBmsStatus1     = 0x0FF28,  //!< 0x18FF28F4  BMS  100 ms  SOC, current, voltage, fault
    kPgnBmsStatus2     = 0x0FE28,  //!< 0x18FE28F4  BMS  100 ms  cell extremes, discharge limit
    kPgnBmsCellVoltage = 0x0C800,  //!< 0x18C828F4  BMS  500 ms  multi-frame, PF 200..248
    kPgnBmsTemperature = 0x0B400,  //!< 0x18B428F4  BMS  500 ms  multi-frame, PF 180..198
    kPgnBmsChargeReq   = 0x00600,  //!< 0x1806E5F4  BMS 1000 ms  to the charger
    kPgnMcuStatus1     = 0x0F560,  //!< 0x18F560EF  MCU   50 ms  gear, SPEED, odometer
    kPgnMcuStatus2     = 0x0FA60,  //!< 0x18FA60EF  MCU   50 ms  voltage, current, temperatures
    kPgnShared0FF50    = 0x0FF50,  //!< charger feedback AND multimedia — see note 1
};

/* ── Multi-frame page bases ────────────────────────────────────────────────
 * The cell-voltage and temperature messages are paged: the PF byte counts up
 * from a base, and the page index says which cells or probes a frame carries.
 * The bases are what turn a PF back into an index.
 */
const uint8_t kCellVoltagePfBase = 200;  //!< 0xC8; PF < 249; 4 cells per frame
const uint8_t kCellVoltagePfMax  = 248;
const uint8_t kTemperaturePfBase = 180;  //!< 0xB4; PF < 199; 8 probes per frame
const uint8_t kTemperaturePfMax  = 198;

/* ── Scaling ───────────────────────────────────────────────────────────────
 * Named rather than written at the site that uses them, because every one of
 * these appears in a decode AND in a plausibility check, and a factor that
 * disagrees with itself is a value that passes its own sanity test.
 */
const double kSocPercentPerBit      = 1.0;
const double kPackCurrentAPerBit    = 0.1;
const double kPackCurrentOffsetA    = -500.0;  //!< raw 0 means -500 A; charging is NEGATIVE
const double kPackVoltageVPerBit    = 0.1;
const double kCellVoltageMvPerBit   = 1.0;
const double kTemperatureCPerBit    = 1.0;
const double kTemperatureOffsetC    = -40.0;
const double kDischargeLimitAPerBit = 0.1;
const double kChargeVoltageVPerBit  = 0.1;
const double kChargeCurrentAPerBit  = 0.1;
const double kMotorSpeedRpmPerBit   = 1.0;
const double kOdometerKmPerBit      = 0.1;
const double kVehicleSpeedKphPerBit = 1.0;   //!< 1 kph resolution — coarse, see below
const double kBatteryVoltageVPerBit = 0.1;
const double kMotorCurrentAPerBit   = 0.1;
const double kMotorTempCPerBit      = 0.1;
const double kControllerTempCPerBit = 0.1;

/*! Warning thresholds the document names for the two temperatures. */
const double kMotorTempWarnC      = 130.0;
const double kControllerTempWarnC =  70.0;

}  // namespace can
}  // namespace ugv

#endif  // UGV_CAN_PROTOCOL_HPP
