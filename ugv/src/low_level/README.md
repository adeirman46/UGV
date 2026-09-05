# low_level — STM32G474RE

Four PlatformIO projects, four shared modules, and host tests that need no board.

```
modules/                 shared libraries — include/<name>/ + src/
├── ugv_board/           the pinout. Every project includes it; none redefines it.
├── ugv_link/            the wire protocol. ALSO compiled into the ROS 2 bridge.
├── ugv_imu_mra02/       MRA02 decoder + the gravity-removal transform
├── ugv_gnss_rtk/        DFRobot rover over UART, with its four silent traps handled
└── ugv_ekf/             6-state loosely-coupled GNSS/INS filter

projects/                one PlatformIO project each — separate builds, separate flashes
├── gnss_rtk/            the receiver, alone
├── imu/                 the IMU, alone
├── sensor_hub/          THE FLIGHT FIRMWARE — both, fused, + commands + e-stop
└── diag_uart_probe/     "is anything on that wire, and at what baud?"

tests/                   host tests — CMake, no board, a tenth of a second
```

## One project per sensor

A project you can build in isolation is a project you can **bring up** in
isolation. When a position looks wrong in `sensor_hub` it could be the receiver,
the IMU, the mounting sign or the filter. When it looks wrong in `gnss_rtk` there
is exactly one suspect.

What they do **not** have separately is the board, the toolchain or the pinout.
Those are shared through [`modules/ugv_board`](modules/ugv_board/include/ugv_board/pinout.hpp)
and [`projects/common.ini`](projects/common.ini) — a pin number in four
`platformio.ini` files will eventually disagree with itself, and the symptom is
the standalone `imu` project working on the bench while `sensor_hub` reads
silence from the same physical module.

## Measured on the reference vehicle

Nucleo-G474RE, ST-LINK V3E, MRA02 on USART3, DFRobot rover on USART1.

| | flash | RAM | measured |
|---|---|---|---|
| `sensor_hub` | 64.0 KB (12%) | 6.2 KB (4.7%) | IMU 23 Hz · GNSS 1 Hz · fused 23 Hz · 0 bad frames |
| `gnss_rtk` | 43.9 KB | | 1 Hz, 17 satellites, 2.97 m standalone |
| `imu` | 27.0 KB | | 25.0 Hz, gravity 9.82, 1 bad frame in 2297 |
| `diag_uart_probe` | 22.9 KB | | — |

## Two bugs real hardware found that the bench did not

Both are worth reading before changing anything in `sensor_hub`.

**A blocking sensor call starving another sensor.** The GNSS driver's register
reads block for up to 125 ms. Unpaced, they held the loop at 99% and dropped the
IMU from 25 Hz to 20.6 with **nine bad frames a second** — the GNSS half starving
the inertial half of the very filter it feeds. The fix was three things: pace the
GNSS poll to 5 Hz (it solves at 1 Hz, so nothing is missed), raise
`SERIAL_RX_BUFFER_SIZE` from the core's 64-byte default to 512, and drain the IMU
again immediately after the GNSS call returns. Bad frames went to zero.

**A race in the IMU baud sweep.** On a successful probe the code set
`g_last_imu_ms = 0`, and `maybe_start_probe()` then restarted the sweep before a
single sample had arrived — resetting the port, so no sample ever arrived, so it
swept again. Sixty-five `imu-lost` events a second, an IMU rate of 1.0 Hz on a
perfectly working module, and a filter stuck in `degraded`. The tell was
`imu-lost,after=26177ms`: the "after" was the whole uptime, meaning nothing had
*ever* been received. Whether it happened at all depended on where `millis()` was
when the first probe finished, which is why it survived several bench runs.

## Everything is `-Werror`

On a part with no debugger attached, a truncation warning is the only notice you
get before a coordinate silently overflows in a vehicle. It has already caught a
`snprintf` that could produce an invalid timestamp from a corrupted register
read, a `delete` through a polymorphic base with a non-virtual destructor, and a
dead variable left behind by a refactor.

## Build and flash

```bash
./scripts/ugv.sh flash sensor_hub     # or gnss_rtk · imu · diag
./scripts/ugv.sh build firmware       # all four, no upload — what CI does
./scripts/ugv.sh test                 # the host tests
```

Or directly, with PlatformIO installed:

```bash
cd projects/sensor_hub && pio run -t upload && pio device monitor
```
