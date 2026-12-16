// sbus_to_ethernet_safe.cpp (the copy next to this test) on a PC: the packet it sends the front Teensy every 22 ms.
// Its guard is sbus_to_uart_safe.cpp's, unchanged (alt_codes/safe_teensy/test_sbus_to_uart_safe.cpp checks it), and
// alt_codes/auto_rf_teensy_safe's test runs this code in front of the front Teensy. From RE_UGV_UART:
//
//   g++ -std=c++17 -Wall -Wextra alt_codes/sbus_to_ethernet_safe/test_sbus_to_ethernet_safe.cpp -o /tmp/t && /tmp/t
//
// test_sbus_to_ethernet.cpp runs the same on sbus_to_ethernet.cpp (FULL SPEED).
#include <cstdio>
#include <cstring>

#ifndef FIRMWARE
#define FIRMWARE "sbus_to_ethernet_safe.cpp"
#define NAME "sbus_to_ethernet_safe"
#endif
#include FIRMWARE

static int fails = 0;
#define CHECK(cond, ...)                                    \
  do {                                                      \
    if (!(cond)) {                                          \
      fails++;                                              \
      std::printf("  FAIL line %d: %s: ", __LINE__, #cond); \
      std::printf(__VA_ARGS__);                             \
      std::printf("\n");                                    \
    }                                                       \
  } while (0)

static uint16_t rd16(const uint8_t * p) { return (uint16_t)(p[0] | p[1] << 8); }
static uint32_t rd32(const uint8_t * p) { return (uint32_t)(p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24); }

static void test_crc16()
{
  const uint8_t check[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  CHECK(rear::crc16(check, 9) == 0x29B1, "CRC-16/CCITT-FALSE's check value (got %04X)", rear::crc16(check, 9));
}

static void test_layout()
{
  uint8_t frame[ugv::kFrameLen];
  ugv::Fields fl = {20000, 21000, 22000, 23000, ugv::kGearD, ugv::kLinkOk};
  ugv::build(fl, frame);
  uint16_t raw[16];
  for (int i = 0; i < 16; i++) raw[i] = (uint16_t)(100 + 97 * i);
  uint8_t p[rear::kPacketLen];
  rear::pack(frame, raw, rear::kFlagRadio | rear::kFlagHost, 4, 10, 30, 0x01020304u, p);
  CHECK(rear::kPacketLen == 63, "63 bytes (%d)", rear::kPacketLen);
  CHECK(std::memcmp(p, "UGRF", 4) == 0 && p[4] == 1, "magic and version");
  CHECK(p[5] == 0x05 && p[6] == 4 && p[7] == 10 && p[8] == 30 && p[9] == 0, "flags, state, limits");
  CHECK(rd32(p + 10) == 0x01020304u, "seq, little-endian (%08X)", rd32(p + 10));
  CHECK(std::memcmp(p + 14, frame, ugv::kFrameLen) == 0, "the UGV frame at 14");
  bool raw_ok = true;
  for (int i = 0; i < 16; i++) raw_ok &= rd16(p + 29 + 2 * i) == raw[i];
  CHECK(raw_ok, "the 16 channels at 29, little-endian");
  CHECK(rd16(p + 61) == rear::crc16(p, 61), "the CRC of bytes 0..60 at 61");
  ugv::Fields back;
  CHECK(ugv::parse(p + 14, back) && back.throttle == 23000 && back.gear == ugv::kGearD, "the frame inside parses");
}

static void test_states()
{
  const safe::Guard::State all[] = {safe::Guard::kLost, safe::Guard::kKill, safe::Guard::kDisarmed,
                                    safe::Guard::kArming, safe::Guard::kArmed, safe::Guard::kGearCut,
                                    safe::Guard::kStopped};
  for (int i = 0; i < 7; i++) CHECK(rear::wire_state(all[i]) == i, "state %d on the wire as %d", i, rear::wire_state(all[i]));
}

// What send_frame() packs: the guard's frame, as it would go to the UGV, from power-up to driving.
static void test_guard_frames()
{
  safe::Guard g;
  uint16_t raw[16];
  for (int i = 0; i < 16; i++) raw[i] = ugv::calib_for(i + 1).mid;
  uint32_t now = 1000;
  uint8_t frame[ugv::kFrameLen], p[rear::kPacketLen];
  ugv::build(g.update(raw, true, now), frame);
  rear::pack(frame, raw, rear::kFlagRadio, rear::wire_state(g.state()), (uint8_t)g.limit(), (uint8_t)g.rotate_limit(), 0, p);
  CHECK(p[14 + 12] == ugv::kLinkLost && p[6] == 3, "power-up, at rest: the radio-lost frame, ARMING (%u)", p[6]);
  for (; now < 1000 + safe::ARM_HOLD_MS + 50; now += 22) ugv::build(g.update(raw, true, now), frame);
  rear::pack(frame, raw, rear::kFlagRadio, rear::wire_state(g.state()), (uint8_t)g.limit(), (uint8_t)g.rotate_limit(), 1, p);
  CHECK(p[14 + 12] == ugv::kLinkOk && p[6] == 4, "2 s at rest: armed, link OK (%u)", p[6]);
  CHECK(p[7] == safe::SPEED_LIMIT_PCT && p[8] == safe::ROTATE_LIMIT_PCT, "the limits: %u %u", p[7], p[8]);
#ifdef UGV_FULL_SPEED
  CHECK(safe::SPEED_LIMIT_PCT == 100, "FULL SPEED: 100 %% (%d)", safe::SPEED_LIMIT_PCT);
#else
  CHECK(safe::SPEED_LIMIT_PCT == 10, "SAFE: 10 %% (%d)", safe::SPEED_LIMIT_PCT);
#endif
}

int main()
{
  test_crc16();
  test_layout();
  test_states();
  test_guard_frames();
  std::printf(fails ? "%d FAILED\n" : "all " NAME " tests passed\n", fails);
  return fails ? 1 : 0;
}
