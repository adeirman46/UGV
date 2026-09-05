/*!
 * @file  test_ugv_can.cpp
 * @brief The chassis CAN decoders, against bytes whose meaning is known.
 *
 * Every case here is either a value taken straight from the vendor tables, or a
 * way the protocol is documented ambiguously and could be decoded backwards
 * without anything complaining.
 */
#include "ugv_check.hpp"
#include "ugv_can/messages.hpp"

#include <cstring>

using namespace ugv::can;

namespace {

Frame make(uint32_t id, const uint8_t (&d)[8], uint8_t dlc = 8)
{
    Frame f;
    f.id = id;
    f.dlc = dlc;
    std::memcpy(f.data, d, 8);
    return f;
}

/* ── The identifier ───────────────────────────────────────────────────────── */

// Every ID in the vendor document, taken apart. A transcription slip in
// protocol.hpp cannot survive this.
void test_documented_ids()
{
    struct Case { uint32_t id; uint8_t sa; uint32_t pgn; bool addressed; };
    const Case cases[] = {
        {0x18FF28F4, kAddrBms,     kPgnBmsStatus1,     false},
        {0x18FE28F4, kAddrBms,     kPgnBmsStatus2,     false},
        {0x18C828F4, kAddrBms,     kPgnBmsCellVoltage, true },
        {0x18B428F4, kAddrBms,     kPgnBmsTemperature, true },
        {0x1806E5F4, kAddrBms,     kPgnBmsChargeReq,   true },
        {0x18FF50E5, kAddrCharger, kPgnShared0FF50,    false},
        {0x18F560EF, kAddrMcu,     kPgnMcuStatus1,     false},
        {0x18FA60EF, kAddrMcu,     kPgnMcuStatus2,     false},
        {0x18FF5028, kAddrDisplay, kPgnShared0FF50,    false},
    };
    for (const auto& c : cases) {
        const Id id = decode_id(c.id);
        CHECK(id.priority == 6);          // every message in this protocol
        CHECK(id.sa == c.sa);
        CHECK(id.pgn == c.pgn);
        CHECK(id.addressed() == c.addressed);
        // Round-trip: what we decoded must rebuild the same identifier.
        CHECK(encode_id(id.priority, id.pgn, id.sa, id.ps) == c.id);
    }
}

/* The collision that makes a PGN-only dispatcher wrong.
 *
 * The multimedia message and the charger feedback message share PGN 0x0FF50 and
 * differ only in source address. A decoder keyed on PGN alone would feed charger
 * volts into the user-mode field and never notice. */
void test_shared_pgn_needs_the_source_address()
{
    CHECK(pgn_of(0x18FF5028) == pgn_of(0x18FF50E5));
    CHECK(decode_id(0x18FF5028).sa != decode_id(0x18FF50E5).sa);

    // 600 V, 30 A — obviously a charger, not a user mode.
    const uint8_t d[8] = {0x70, 0x17, 0x2C, 0x01, 0x20, 0, 0, 0};

    ChargerFeedback cf;
    MultimediaStatus mm;

    // From the charger: decodes as charger, refused as multimedia.
    CHECK(decode_charger_feedback(make(0x18FF50E5, d), cf));
    CHECK(!decode_multimedia(make(0x18FF50E5, d), mm));

    // From the display: the other way round.
    CHECK(!decode_charger_feedback(make(0x18FF5028, d), cf));
    CHECK(decode_multimedia(make(0x18FF5028, d), mm));
}

/* ── BMS ──────────────────────────────────────────────────────────────────── */

void test_bms_status1()
{
    // SOC 85%. Current raw 5000 -> 0 A exactly (the offset's zero point).
    // Voltage raw 7200 -> 720.0 V.
    uint8_t d[8] = {0};
    d[0] = 0b00011001;      // bits 1,4,5: cable connected, ready, discharge closed
    d[1] = 85;
    d[2] = 0x88; d[3] = 0x13;   // 5000 LE
    d[4] = 0x20; d[5] = 0x1C;   // 7200 LE
    d[6] = kFaultNone;
    d[7] = 0;

    BmsStatus1 s;
    CHECK(decode_bms_status1(make(0x18FF28F4, d), s));
    CHECK(s.charge_cable_connected);
    CHECK(!s.charging);
    CHECK(s.ready);
    CHECK(s.discharge_contactor_closed);
    CHECK(!s.charge_contactor_closed);
    CHECK_NEAR(s.soc_percent, 85.0, 1e-9);
    CHECK_NEAR(s.pack_current_a, 0.0, 1e-9);
    CHECK_NEAR(s.pack_voltage_v, 720.0, 1e-9);
    CHECK(s.fault_level == kFaultNone);
}

/* The offset that makes charging negative.
 *
 * raw 0 is -500 A, raw 5000 is 0 A, raw 10000 is +500 A. Dropping the offset —
 * the easy mistake — turns a 50 A charge into a 450 A discharge, which is a
 * plausible number that would drive a state-of-charge estimate the wrong way. */
void test_pack_current_offset_makes_charging_negative()
{
    struct Case { uint16_t raw; double amps; };
    const Case cases[] = {{0, -500.0}, {4500, -50.0}, {5000, 0.0}, {5500, 50.0}, {10000, 500.0}};

    for (const auto& c : cases) {
        uint8_t d[8] = {0};
        d[2] = static_cast<uint8_t>(c.raw & 0xFF);
        d[3] = static_cast<uint8_t>(c.raw >> 8);
        BmsStatus1 s;
        CHECK(decode_bms_status1(make(0x18FF28F4, d), s));
        CHECK_NEAR(s.pack_current_a, c.amps, 1e-9);
    }
}

void test_bms_status2()
{
    uint8_t d[8] = {0};
    d[0] = 0xA0; d[1] = 0x0F;   // 4000 mV max cell
    d[2] = 0x50; d[3] = 0x0F;   // 3920 mV min cell
    d[4] = 65;                  // 65 - 40 = 25 C
    d[5] = 60;                  // 20 C
    d[6] = 0xE8; d[7] = 0x03;   // 1000 -> 100.0 A

    BmsStatus2 s;
    CHECK(decode_bms_status2(make(0x18FE28F4, d), s));
    CHECK_NEAR(s.cell_voltage_max_mv, 4000.0, 1e-9);
    CHECK_NEAR(s.cell_voltage_min_mv, 3920.0, 1e-9);
    CHECK_NEAR(s.cell_voltage_spread_mv(), 80.0, 1e-9);
    CHECK_NEAR(s.cell_temp_max_c, 25.0, 1e-9);
    CHECK_NEAR(s.cell_temp_min_c, 20.0, 1e-9);
    CHECK_NEAR(s.discharge_limit_a, 100.0, 1e-9);
}

// The temperature offset: raw 0 is -40 C, not 0 C. A pack reading 0 C on a warm
// day is the tell that it has been dropped.
void test_temperature_offset()
{
    uint8_t d[8];
    for (int i = 0; i < 8; ++i) d[i] = static_cast<uint8_t>(40 + i * 5);   // 0,5,...,35 C

    BmsTemperatures t;
    CHECK(decode_bms_temperatures(make(0x18B428F4, d), t));
    CHECK(t.first_probe_index == 1);
    CHECK(t.count == 8);
    for (int i = 0; i < 8; ++i) CHECK_NEAR(t.probe_c[i], i * 5.0, 1e-9);
}

// The paged messages: the PF byte carries the page, and it is NOT part of the
// PGN for these PDU1 messages — so it has to come from the raw identifier.
void test_paging()
{
    uint8_t d[8] = {0xA0, 0x0F, 0xA1, 0x0F, 0xA2, 0x0F, 0xA3, 0x0F};

    // Page 0 (PF 200) carries cells 1..4; page 3 (PF 203) carries 13..16.
    BmsCellVoltages v0, v3;
    CHECK(decode_bms_cell_voltages(make(0x18C828F4, d), v0));
    CHECK(v0.first_cell_index == 1);
    CHECK_NEAR(v0.cell_mv[0], 4000.0, 1e-9);
    CHECK_NEAR(v0.cell_mv[3], 4003.0, 1e-9);

    CHECK(decode_bms_cell_voltages(make(0x18CB28F4, d), v3));   // PF 0xCB = 203
    CHECK(v3.first_cell_index == 13);

    // Temperatures page 2 (PF 182) carries probes 17..24.
    BmsTemperatures t2;
    CHECK(decode_bms_temperatures(make(0x18B628F4, d), t2));    // PF 0xB6 = 182
    CHECK(t2.first_probe_index == 17);

    // A PF outside the documented window is not this message.
    BmsCellVoltages bad;
    CHECK(!decode_bms_cell_voltages(make(0x18FA28F4, d), bad)); // PF 250 > 248
}

/* ── Charger ──────────────────────────────────────────────────────────────── */

/* The byte order the vendor document gives twice, in opposite directions.
 *
 * Section 1.7 says BYTE1 is the HIGH byte; section 5, same message ID, says LOW.
 * The plausibility check exists exactly for this: swapped, 60.0 V decodes as
 * 2252.2 V, which no charger produces. */
void test_charger_byte_order_is_caught_by_the_plausibility_check()
{
    // 60.0 V = raw 600 = 0x0258, little-endian.
    uint8_t le[8] = {0x58, 0x02, 0x2C, 0x01, 0x20, 0, 0, 0};
    ChargerFeedback ok;
    CHECK(decode_charger_feedback(make(0x18FF50E5, le), ok));
    CHECK_NEAR(ok.output_voltage_v, 60.0, 1e-9);
    CHECK_NEAR(ok.output_current_a, 30.0, 1e-9);
    CHECK(ok.charging);
    CHECK(!ok.any_fault());
    CHECK(charger_feedback_is_plausible(ok));

    // The same bytes as a big-endian sender would put them.
    uint8_t be[8] = {0x02, 0x58, 0x01, 0x2C, 0x20, 0, 0, 0};
    ChargerFeedback swapped;
    CHECK(decode_charger_feedback(make(0x18FF50E5, be), swapped));
    CHECK(swapped.output_voltage_v > 1000.0);
    CHECK(!charger_feedback_is_plausible(swapped));   // the point of the check
}

void test_charger_faults()
{
    uint8_t d[8] = {0x58, 0x02, 0x2C, 0x01, 0x00, 0, 0, 0};
    d[4] = 0b10000001;   // bit 1 hardware fault, bit 8 battery disconnected
    ChargerFeedback f;
    CHECK(decode_charger_feedback(make(0x18FF50E5, d), f));
    CHECK(f.hardware_fault);
    CHECK(f.battery_disconnected);
    CHECK(!f.charging);
    CHECK(f.any_fault());
}

/* ── Motor controller ─────────────────────────────────────────────────────── */

void test_mcu_status1()
{
    uint8_t d[8] = {0};
    // gear 01 forward (bits 1-2), no brake (bit 3), mode 10 = high-speed
    // (bits 4-5, bit 4 the LSB, so the 1 goes in bit 5), ready (bit 6).
    d[0] = 0b00110001;
    d[1] = 0;
    d[2] = 0xB8; d[3] = 0x0B;   // 3000 rpm
    d[4] = 0xE8; d[5] = 0x03;   // 1000 -> 100.0 km
    d[6] = 11;                  // 11 kph

    McuStatus1 s;
    CHECK(decode_mcu_status1(make(0x18F560EF, d), s));
    CHECK(s.gear == kGearForward);
    CHECK(!s.brake_on);
    CHECK(s.drive_mode == kModeHighSpeed);
    CHECK(s.controller_ready);
    CHECK_NEAR(s.motor_speed_rpm, 3000.0, 1e-9);
    CHECK_NEAR(s.odometer_km, 100.0, 1e-9);
    CHECK_NEAR(s.vehicle_speed_kph, 11.0, 1e-9);
}

/* This vehicle has two motors and the vendor document describes one controller.
 * The decoder must therefore accept the message from ANY source address — a
 * second controller answering from an undocumented address is data, not noise. */
void test_mcu_accepts_any_source_address()
{
    uint8_t d[8] = {0};
    d[0] = 0b00000001;
    d[2] = 0xB8; d[3] = 0x0B;

    McuStatus1 a, b;
    CHECK(decode_mcu_status1(make(0x18F560EF, d), a));   // documented, SA 0xEF
    CHECK(decode_mcu_status1(make(0x18F560EE, d), b));   // a second one, SA 0xEE
    CHECK_NEAR(a.motor_speed_rpm, b.motor_speed_rpm, 1e-9);
    CHECK(decode_id(0x18F560EE).sa == 0xEE);             // and they stay tellable apart
}

void test_mcu_status2()
{
    uint8_t d[8] = {0};
    d[0] = 0xE0; d[1] = 0x2E;   // 12000 -> 1200.0 V? no: 0.1 V/bit -> 1200.0
    d[2] = 0x2C; d[3] = 0x01;   // 300 -> 30.0 A
    d[4] = 0xD0; d[5] = 0x07;   // 2000 -> 200.0 C (over the 130 C warning)
    d[6] = 0x84; d[7] = 0x03;   // 900 -> 90.0 C (over the 70 C warning)

    McuStatus2 s;
    CHECK(decode_mcu_status2(make(0x18FA60EF, d), s));
    CHECK_NEAR(s.motor_current_a, 30.0, 1e-9);
    CHECK_NEAR(s.motor_temp_c, 200.0, 1e-9);
    CHECK_NEAR(s.controller_temp_c, 90.0, 1e-9);
    CHECK(s.motor_over_temp());
    CHECK(s.controller_over_temp());
}

/* ── Rejection ────────────────────────────────────────────────────────────── */

// A short frame must not be decoded. Filling in what fits leaves a struct that
// is partly the message and partly whatever was in memory.
void test_short_frames_are_rejected()
{
    const uint8_t d[8] = {0};
    BmsStatus1 s;
    for (uint8_t dlc = 0; dlc < 8; ++dlc) {
        CHECK(!decode_bms_status1(make(0x18FF28F4, d, dlc), s));
    }
    CHECK(decode_bms_status1(make(0x18FF28F4, d, 8), s));
}

// A decoder must refuse a message that is not its own, even from the right node.
void test_wrong_pgn_is_rejected()
{
    const uint8_t d[8] = {0};
    BmsStatus1 s1;
    BmsStatus2 s2;
    McuStatus1 m1;
    CHECK(!decode_bms_status1(make(0x18FE28F4, d), s1));   // status2's id
    CHECK(!decode_bms_status2(make(0x18FF28F4, d), s2));   // status1's id
    CHECK(!decode_mcu_status1(make(0x18FA60EF, d), m1));   // mcu2's id
}

void test_names()
{
    CHECK(std::strcmp(address_name(kAddrBms), "BMS") == 0);
    CHECK(std::strcmp(gear_name(kGearReverse), "reverse") == 0);
    CHECK(std::strcmp(fault_level_name(kFaultSevere), "SEVERE-stop-now") == 0);
}

}  // namespace

int main()
{
    test_documented_ids();
    test_shared_pgn_needs_the_source_address();
    test_bms_status1();
    test_pack_current_offset_makes_charging_negative();
    test_bms_status2();
    test_temperature_offset();
    test_paging();
    test_charger_byte_order_is_caught_by_the_plausibility_check();
    test_charger_faults();
    test_mcu_status1();
    test_mcu_accepts_any_source_address();
    test_mcu_status2();
    test_short_frames_are_rejected();
    test_wrong_pgn_is_rejected();
    test_names();
    return ugv_check::report("ugv_can");
}
