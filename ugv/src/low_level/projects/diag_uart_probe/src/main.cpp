/*!
 * @file  main.cpp
 * @brief diag_uart_probe — "is anything on that wire, and at what baud?"
 *
 * Flash this when a sensor is silent. It answers the questions in the order the
 * faults actually occur in, which is not the order people usually guess:
 *
 *   1. Do ANY bytes arrive, on any candidate pin, at any candidate baud?
 *        no  -> power, ground, or the TX/RX pair not crossed. Baud is irrelevant
 *               and every minute spent on it is wasted.
 *        yes -> the wiring is fine and only the framing is wrong. Go to 2.
 *
 *   2. Do whole checksummed MRA02 frames decode at that baud?
 *        yes -> that is the rate. Set UGV_IMU_BAUD and flash sensor_hub.
 *        no  -> it is not an MRA02, or its protocol has been changed. The hex
 *               dump below is what you need to say which.
 *
 * A module at the wrong baud is NOT silent — it delivers a steady stream of
 * bytes that never decode. So "bytes arrived" and "frames decoded" are reported
 * separately, because they are separate faults with separate fixes, and a probe
 * that conflates them sends you to the wrong end of the vehicle.
 *
 *     pio run -e diag_uart_probe -t upload && pio device monitor
 *
 * Output is plain text, not $UGV sentences: this is read by a human at a bench,
 * and the whole point is that it stays readable when nothing else works.
 */
#include <Arduino.h>

#include "ugv_imu_mra02/imu_mra02.hpp"

namespace {

/*! Candidate RX pins, in the order a fault is likely to be on them.
 *
 *  Only RX matters: every sensor on this vehicle streams unprompted, so nothing
 *  has to be transmitted to make bytes appear. The paired TX is listed for the
 *  wiring table, not because it is used. */
struct Candidate
{
    const char* name;
    uint32_t    rx;
    uint32_t    tx;
};

const Candidate kPins[] = {
    { "USART1 rx=PA10 tx=PA9   (Arduino D2/D8)  — GNSS in sensor_hub", PA10, PA9  },
    { "USART3 rx=PB11 tx=PB10  (Morpho CN10)    — IMU in sensor_hub",  PB11, PB10 },
    { "UART4  rx=PC11 tx=PC10  (Morpho CN7)     — the spare",          PC11, PC10 },
    { "USART1 rx=PB7  tx=PB6   (Arduino D10)    — alternate mapping",  PB7,  PB6  },
};
const size_t kPinN = sizeof(kPins) / sizeof(kPins[0]);

const uint32_t kBauds[] = { 115200, 9600, 921600, 460800, 57600, 38400, 19200, 4800 };
const size_t   kBaudN   = sizeof(kBauds) / sizeof(kBauds[0]);

//! Long enough for three MRA02 readings at 25 Hz, so "no frames" means no
//! frames rather than "we did not wait".
const uint32_t kListenMs = 500;

//! At most this many bytes of any one candidate get dumped. A wrong-baud stream
//! is endless, and a wall of hex tells you nothing the first 32 bytes did not.
const uint8_t kDumpMax = 32;

struct Outcome
{
    uint32_t bytes = 0;
    uint32_t frames_ok = 0;
    uint32_t frames_bad = 0;
    uint8_t  sample[kDumpMax];
    uint8_t  sample_n = 0;
};

Outcome listen(const Candidate& c, uint32_t baud)
{
    HardwareSerial port(c.rx, c.tx);
    port.begin(baud);

    ugv::imu::Mra02Decoder dec;
    Outcome o;

    const uint32_t until = millis() + kListenMs;
    while (static_cast<int32_t>(millis() - until) < 0) {
        while (port.available() > 0) {
            const uint8_t b = static_cast<uint8_t>(port.read());
            ++o.bytes;
            if (o.sample_n < kDumpMax) o.sample[o.sample_n++] = b;
            dec.feed(&b, 1);
        }
    }
    o.frames_ok  = dec.frames_ok();
    o.frames_bad = dec.frames_bad();
    port.end();
    return o;
}

void dump(const Outcome& o)
{
    Serial.print("        first bytes:");
    for (uint8_t i = 0; i < o.sample_n; ++i) {
        Serial.print(' ');
        if (o.sample[i] < 0x10) Serial.print('0');
        Serial.print(o.sample[i], HEX);
    }
    Serial.println();
    // 0x7E 0x23 is the MRA02 header, and '$' (0x24) means the device is
    // streaming NMEA rather than the framed protocol — two different devices on
    // the far end, and the bytes say which without any further probing.
    for (uint8_t i = 0; i + 1 < o.sample_n; ++i) {
        if (o.sample[i] == 0x7E && o.sample[i + 1] == 0x23) {
            Serial.println("        ^ MRA02 header (7E 23) present — this is the right baud");
            return;
        }
    }
    for (uint8_t i = 0; i < o.sample_n; ++i) {
        if (o.sample[i] == '$') {
            Serial.println("        ^ '$' present — this device streams NMEA, not MRA02 frames");
            return;
        }
    }
}

void sweep()
{
    Serial.println();
    Serial.println("─────────────────────────────────────────────────────────────────");
    Serial.println("UGV UART probe — listening on every candidate pin and baud");
    Serial.println("─────────────────────────────────────────────────────────────────");

    bool any_bytes = false;
    bool any_frames = false;

    for (size_t p = 0; p < kPinN; ++p) {
        Serial.println();
        Serial.print("  "); Serial.println(kPins[p].name);

        for (size_t b = 0; b < kBaudN; ++b) {
            const Outcome o = listen(kPins[p], kBauds[b]);
            if (o.bytes == 0) continue;             // silence needs no line of its own

            any_bytes = true;
            Serial.print("      ");
            Serial.print(kBauds[b]);
            Serial.print(" baud: ");
            Serial.print(o.bytes);
            Serial.print(" bytes, ");
            Serial.print(o.frames_ok);
            Serial.print(" good frames, ");
            Serial.print(o.frames_bad);
            Serial.println(" bad");

            if (o.frames_ok >= 2) {
                any_frames = true;
                Serial.println("        ^^ DECODES. Set UGV_IMU_BAUD to this and flash sensor_hub.");
            } else {
                dump(o);
            }
        }
    }

    Serial.println();
    Serial.println("─────────────────────────────────────────────────────────────────");
    if (any_frames) {
        Serial.println("VERDICT: a sensor was found and decoded. Note the pin and baud above.");
    } else if (any_bytes) {
        Serial.println("VERDICT: bytes arrive but nothing decodes.");
        Serial.println("  The wiring, the power and the ground are all FINE — only the");
        Serial.println("  framing is wrong. Check the part number, or whether the module has");
        Serial.println("  been reconfigured. The hex above says which device it is.");
    } else {
        Serial.println("VERDICT: no bytes at any pin, at any baud.");
        Serial.println("  Baud is NOT the cause — nothing is transmitting at all. In order:");
        Serial.println("    1. Is the module powered? Measure its VCC, do not assume it.");
        Serial.println("    2. Is GND common with the Nucleo's? A module powered from");
        Serial.println("       elsewhere with no shared ground transmits into nothing.");
        Serial.println("    3. Is the pair CROSSED? Module TX must reach the Nucleo's RX.");
        Serial.println("    4. On the GNSS rover: is the mode switch on UART, not I2C? It");
        Serial.println("       is sampled at power-up, so move it BEFORE applying power.");
    }
    Serial.println("─────────────────────────────────────────────────────────────────");
    Serial.println("Re-running in 5 s — move a wire and watch the verdict change.");
}

}  // namespace

void setup()
{
    Serial.begin(115200);
    const uint32_t deadline = millis() + 3000;
    while (!Serial && millis() < deadline) {}
}

void loop()
{
    // Repeats for ever so a wire can be moved and the verdict re-read without
    // reflashing. Debugging with a reflash between every attempt is how an
    // afternoon disappears.
    sweep();
    delay(5000);
}
