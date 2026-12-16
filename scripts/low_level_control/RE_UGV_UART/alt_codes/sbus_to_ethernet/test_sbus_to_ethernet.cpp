// sbus_to_ethernet.cpp (the copy next to this test, FULL SPEED) on a PC: test_sbus_to_ethernet_safe.cpp's checks.
// From RE_UGV_UART:
//
//   g++ -std=c++17 -Wall -Wextra alt_codes/sbus_to_ethernet/test_sbus_to_ethernet.cpp -o /tmp/t && /tmp/t
//
// The path is from alt_codes/sbus_to_ethernet_safe/, where the checks are.
#define FIRMWARE "../sbus_to_ethernet/sbus_to_ethernet.cpp"
#define NAME "sbus_to_ethernet"
#include "../sbus_to_ethernet_safe/test_sbus_to_ethernet_safe.cpp"
