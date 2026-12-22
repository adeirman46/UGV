// auto_rf_teensy.cpp (the copy next to this test) on a PC, with the rear Teensy's sbus_to_ethernet.cpp (FULL SPEED) in
// front of it: test_auto_rf_teensy_safe.cpp's checks. From RE_UGV_UART:
//
//   g++ -std=c++17 -Wall -Wextra alt_codes/auto_rf_teensy/test_auto_rf_teensy.cpp -o /tmp/t && /tmp/t
//
// The paths are from alt_codes/auto_rf_teensy_safe/, where the checks are.
#define FIRMWARE "../auto_rf_teensy/auto_rf_teensy.cpp"
#define REAR "../sbus_to_ethernet/sbus_to_ethernet.cpp"
#define NAME "auto_rf_teensy"
#define STICKS_FULL  // the console's sticks: full throttle and pivot power (MANUAL_MAX_PCT, ROT_SPEED_MAX_PCT 100)
#include "../auto_rf_teensy_safe/test_auto_rf_teensy_safe.cpp"
