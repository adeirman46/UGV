// sbus_to_uart.cpp (the full-speed build) on a PC (its protocol part; the Teensy part is #ifdef ARDUINO): the
// frame against every
// frame recorded from the CH32V003, and the mapping against the module's own numbers. From RE_UGV_UART:
//
//   g++ -std=c++17 -Wall -Wextra alt_codes/default_teensy/test_sbus_to_uart.cpp -o /tmp/test_sbus_to_uart
//   /tmp/test_sbus_to_uart logs
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include "sbus_to_uart.cpp"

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

static std::vector<std::vector<uint8_t>> frames_in(const std::filesystem::path & log)
{
  std::vector<std::vector<uint8_t>> out;
  std::ifstream in(log);
  std::string line;
  while (std::getline(in, line)) {
    std::istringstream ss(line);
    std::string t, hex;
    if (!(ss >> t)) continue;
    std::vector<uint8_t> p;
    while (ss >> hex) p.push_back((uint8_t)std::strtoul(hex.c_str(), nullptr, 16));
    if (p.size() == ugv::kFrameLen && p[0] == ugv::kStart) out.push_back(p);
  }
  return out;
}

int main(int argc, char ** argv)
{
  // CRC-8 (poly 0x07): the standard check value
  const char * check = "123456789";
  CHECK(ugv::crc8((const uint8_t *)check, 9) == 0xF4, "crc8 = %02X", ugv::crc8((const uint8_t *)check, 9));

  // The mapping, against values the module itself sent with the sticks at rest
  const struct { uint16_t raw, value; } points[] = {
    {174, 0}, {992, 20000}, {1811, 40000}, {994, 20048}, {996, 20097}, {989, 19926}, {987, 19877}, {0, 0},
    {2047, 40000}};
  for (auto & p : points) {
    const uint16_t v = ugv::channel_value(p.raw, ugv::kStick);
    CHECK(v == p.value, "raw %u -> %u, want %u", p.raw, v, p.value);
  }
  // Overrides: us -> raw -> value lands within one S.Bus step of 40 x (us - 1000)
  int worst = 0;
  for (int us = 1000; us <= 2000; us++) {
    const int v = ugv::channel_value(ugv::raw_from_us(us, ugv::kStick), ugv::kStick);
    worst = std::max(worst, std::abs(v - 40 * (us - 1000)));
  }
  CHECK(worst <= 25, "us -> raw -> value off by %d", worst);

  // Gear: the switch's three positions
  CHECK(ugv::gear_byte(191) == ugv::kGearD, "D");
  CHECK(ugv::gear_byte(1004) == ugv::kGearN, "N");
  CHECK(ugv::gear_byte(1792) == ugv::kGearR, "R");

  // The failsafe frame is the one the module sent when the radio dropped
  uint8_t f[ugv::kFrameLen];
  ugv::build(ugv::failsafe(), f);
  const uint8_t no_sbus[] = {0xDC, 0xE4, 0x4E, 0x20, 0x4E, 0x20, 0x4E, 0x20, 0x4E, 0x20, 0x00, 0x00, 0x00, 0xCD, 0x99};
  CHECK(std::memcmp(f, no_sbus, sizeof f) == 0, "failsafe frame differs");

  // One S.Bus frame -> the fields: steering full left, throttle max, rotate right, gear D
  uint16_t ch[16];
  for (int i = 0; i < 16; i++) ch[i] = ugv::calib_for(i + 1).mid;
  ch[ugv::kChSteering - 1] = 174;
  ch[ugv::kChThrottle - 1] = 1811;
  ch[ugv::kChRotate - 1] = 1811;
  ch[ugv::kChGear - 1] = 191;
  uint8_t sb[ugv::kSbusLen];
  ugv::sbus_pack(ch, 0, sb);
  uint16_t back[16];
  ugv::sbus_unpack(sb, back);
  CHECK(std::memcmp(ch, back, sizeof ch) == 0, "S.Bus pack/unpack");
  const ugv::Fields x = ugv::from_sbus(back);
  CHECK(x.steering == 0 && x.throttle == 40000 && x.rotate == 40000 && x.rotate_speed == 20000 &&
            x.gear == ugv::kGearD && x.link == ugv::kLinkOk,
        "fields %u %u %u %u %02X %02X", x.rotate, x.rotate_speed, x.steering, x.throttle, x.gear, x.link);
  ugv::build(x, f);
  std::printf("steering full left, throttle max, rotate right, gear D:");
  for (uint8_t b : f) std::printf(" %02X", b);
  std::printf("\n");

  // build / parse, random fields
  std::mt19937 rng(7);
  for (int i = 0; i < 100000; i++) {
    ugv::Fields a{(uint16_t)(rng() % 40001), (uint16_t)(rng() % 40001), (uint16_t)(rng() % 40001),
                  (uint16_t)(rng() % 40001), (uint8_t)rng(), (uint8_t)rng()}, b{};
    ugv::build(a, f);
    if (!ugv::parse(f, b) || std::memcmp(&a, &b, sizeof a) != 0) {
      fails++;
      break;
    }
  }

  // Every frame the CH32V003 sent: parsed, rebuilt, compared byte for byte
  if (argc > 1) {
    size_t total = 0, same = 0;
    for (auto & e : std::filesystem::directory_iterator(argv[1])) {
      if (e.path().extension() != ".log") continue;
      size_t n = 0, s = 0;
      for (auto & p : frames_in(e.path())) {
        ugv::Fields fl;
        n++;
        if (!ugv::parse(p.data(), fl)) continue;
        ugv::build(fl, f);
        s += std::memcmp(f, p.data(), ugv::kFrameLen) == 0;
      }
      std::printf("  %-22s %5zu frames, %5zu rebuilt byte for byte\n", e.path().filename().c_str(), n, s);
      total += n;
      same += s;
    }
    CHECK(total > 0 && same == total, "rebuilt %zu of %zu", same, total);
    std::printf("recorded frames rebuilt byte for byte: %zu of %zu\n", same, total);
  }

  std::printf(fails ? "\n%d FAILED\n" : "\nall passed\n", fails);
  return fails != 0;
}
