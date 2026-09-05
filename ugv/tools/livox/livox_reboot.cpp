// Command a Livox sensor over the network.
//
//     livox_reboot <config.json> [seconds] [reboot|standby|normal|<mode>]
//
// A power cycle is not the same thing. The MID-360 keeps state across one — this
// unit came back from four of them still reporting
//
//     work state   ERROR
//     HMS 0x02100003   scan module is abnormal, the system is trying to recover
//
// A firmware reboot restarts the scan module's own start-up sequence, which is
// the step Livox's recovery advice actually means. livox_ros_driver2 never
// exposes it, so this is the smallest program that can.
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <thread>

#include <string>

#include "livox_lidar_api.h"
#include "livox_lidar_def.h"

namespace {

std::atomic<bool> g_replied{false};
std::atomic<uint32_t> g_handle{0};

std::string IpOf(uint32_t handle) {
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%u.%u.%u.%u", handle & 0xFF,
                (handle >> 8) & 0xFF, (handle >> 16) & 0xFF, (handle >> 24) & 0xFF);
  return buf;
}

void OnWorkMode(livox_status status, uint32_t handle,
                LivoxLidarAsyncControlResponse *response, void * /*client*/) {
  g_replied = true;
  if (status != kLivoxLidarStatusSuccess) {
    std::printf("  REFUSED by %s (status %d)\n", IpOf(handle).c_str(),
                static_cast<int>(status));
    return;
  }
  std::printf("  %s accepted it (ret_code %d)\n", IpOf(handle).c_str(),
              response ? static_cast<int>(response->ret_code) : -1);
}

void OnReboot(livox_status status, uint32_t handle,
              LivoxLidarRebootResponse *response, void * /*client*/) {
  g_replied = true;
  if (status != kLivoxLidarStatusSuccess) {
    std::printf("  reboot REFUSED by %s (status %d)\n", IpOf(handle).c_str(),
                static_cast<int>(status));
    return;
  }
  const int ret = response ? static_cast<int>(response->ret_code) : -1;
  std::printf("  %s accepted the reboot (ret_code %d)\n", IpOf(handle).c_str(), ret);
}

// The SDK hands us the device the moment it finishes discovery. That is the
// only place a handle comes from — there is no "connect to this IP" call.
void OnInfoChange(const uint32_t handle, const LivoxLidarInfo *info, void * /*client*/) {
  if (g_handle != 0) return;
  g_handle = handle;
  std::printf("  found %s%s%s\n", IpOf(handle).c_str(),
              info && info->sn[0] ? "  sn " : "", info ? info->sn : "");
}

}  // namespace

int main(int argc, char **argv) {
  if (argc < 2) {
    std::fprintf(stderr, "usage: livox_reboot <config.json> [seconds]\n");
    return 2;
  }
  const int seconds = argc > 2 ? std::atoi(argv[2]) : 20;
  const std::string what = argc > 3 ? argv[3] : "reboot";

  if (!LivoxLidarSdkInit(argv[1])) {
    std::fprintf(stderr, "  could not initialise the SDK with %s\n", argv[1]);
    std::fprintf(stderr, "  (the usual cause is that the host address in that "
                         "file is not on this machine)\n");
    LivoxLidarSdkUninit();
    return 1;
  }
  SetLivoxLidarInfoChangeCallback(OnInfoChange, nullptr);

  std::printf("  waiting for the sensor to answer discovery …\n");
  for (int i = 0; i < seconds * 10 && g_handle == 0; ++i)
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

  if (g_handle == 0) {
    std::fprintf(stderr, "  no sensor answered in %d s\n", seconds);
    LivoxLidarSdkUninit();
    return 1;
  }

  // Sleep is not cosmetic. The MID-360 holds whatever work mode it was last
  // given: the driver sets Normal at start and nothing ever sets it back, so
  // the scan module keeps spinning after every process has exited. Measured
  // here with no driver running at all: work state Normal, core temperature
  // 68 C and climbing from 50. That is motor life and heat for nothing, and a
  // plausible contributor to the scan-module faults this unit keeps reporting.
  if (what == "sleep" || what == "standby" || what == "normal" ||
      what == "wakeup" || what == "spin" ||
      (what.size() && what[0] >= '0' && what[0] <= '9')) {
    LivoxLidarWorkMode mode = kLivoxLidarNormal;
    // "standby" is kLivoxLidarWakeUp (2), NOT kLivoxLidarSleep (3).
    //
    // Livox's names are the wrong way round for how this reads: on a MID-360,
    // Sleep is REFUSED — ret_code 3 — and WakeUp is the low-power state where
    // the scan motor is stopped. Measured on this unit: mode 3 rejected, mode 2
    // accepted with ret_code 0, work state WakeUp, and zero point packets after.
    if (what == "sleep" || what == "standby")
      mode = kLivoxLidarWakeUp;
    else if (what == "wakeup") mode = kLivoxLidarWakeUp;
    else if (what == "spin")   mode = kLivoxLidarNormal;
    else if (what != "normal")
      mode = static_cast<LivoxLidarWorkMode>(std::atoi(what.c_str()));
    std::printf("  sending work mode %d\n", static_cast<int>(mode));
    SetLivoxLidarWorkMode(g_handle, mode, OnWorkMode, nullptr);
  } else {
    std::printf("  sending reboot\n");
    LivoxLidarRequestReboot(g_handle, OnReboot, nullptr);
  }

  for (int i = 0; i < 100 && !g_replied; ++i)
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  if (!g_replied) std::printf("  no reply — it may have rebooted anyway\n");

  LivoxLidarSdkUninit();
  return g_replied ? 0 : 1;
}
