# Hardware

Every wire, and the two that cross over.

The authoritative copy of the pin assignments is
[`ugv_board/pinout.hpp`](../ugv/src/low_level/modules/ugv_board/include/ugv_board/pinout.hpp) — it is what the firmware compiles against, and all
four low-level projects share it. This page explains the choices; that file
*is* the choices.

---

## The harness

**Board: ST Nucleo-G474RE.**

| Device | Bus | MCU pins | Header | Rate |
|---|---|---|---|---|
| DFRobot GNSS-RTK rover (TEL0171-LoRa, Quectel LC29HDA) | USART1 | PA9 TX · **PA10 RX** | Arduino D8 / D2 | 1 Hz |
| Yahboom MRA02 10-axis IMU | USART3 | PB10 TX · **PB11 RX** | D6 / Morpho CN10 | 25 Hz |
| Host computer (Jetson / Spark / laptop) | USART2 | PA2 TX · PA3 RX | ST-LINK VCP, soldered | 115200 |

```
   DFRobot GNSS-RTK rover                    Yahboom MRA02 IMU
   ┌──────────────────┐                      ┌──────────────────┐
   │ GND  ────────────┼──────┐        ┌──────┼──── GND          │
   │ VCC  ────────────┼───┐  │        │  ┌───┼──── VCC          │
   │ TX   ────────────┼─┐ │  │        │  │ ┌─┼──── TX           │
   │ RX   ──────────┐ │ │ │  │        │  │ │ │ ┌───── RX        │
   └────────────────┼─┼─┼─┼──┼────────┼──┼─┼─┼─┼────────────────┘
                    │ │ │ │  │        │  │ │ │ │
                  PA9 │ │5V GND      GND 5V │ │ PB10
                      │ │                   │ │
                   PA10 │                 PB11 │
                        └── the pair CROSSES ──┘
   ┌────────────────────────────────────────────────────────────┐
   │                    Nucleo-G474RE                           │
   │                                                            │
   │   USART2 / PA2 / PA3  ──►  ST-LINK  ──►  USB  ──►  host    │
   └────────────────────────────────────────────────────────────┘
                 one cable: power, programming, and data
```

### The two that cross over

**Both** sensor pairs cross: the module's **TX** goes to the MCU's **RX**.

Straight-through is the single most common reason a sensor reads as silent, and
from the firmware's side it looks *identical* to a dead module — which is why
[`diag_uart_probe`](../ugv/src/low_level/projects/diag_uart_probe/) exists. It
tells those two apart without unplugging anything.

Only the **RX** pin of each sensor is strictly required. Both modules stream
unprompted and neither is ever commanded, so a missing TX wire is not a fault.
Worth knowing before spending an afternoon on one.

### Ground must be common

A module powered from a different supply with no shared ground transmits into
nothing. If the probe reports `bytes=0`, check this second, right after power.

---

## Three switches and settings that are sampled at power-up

| Thing | Must be | Why it bites |
|---|---|---|
| The mode switch on the GNSS rover | **UART**, not I2C | Sampled at power-up, so it must be moved *before* applying power. A rover left on I2C answers nothing and looks exactly like a wiring fault. |
| MRA02 baud | 115200 (factory) | A module at the wrong baud is **not silent** — it delivers a steady stream that never decodes. The firmware sweeps automatically; `run/imu.sh` shows what it found. |
| `$PAIR864` | **never send it** | It changes the internal LC29H↔co-processor baud, factory-matched at both ends. Moving one end leaves the board unable to answer — including to the command that would undo it. |

---

## Why the GNSS is on UART

DFRobot's own examples prefer I2C, and there is a real reason: **only I2C relays
`$PAIR` configuration through to the LC29H.** On UART the solution rate cannot be
commanded and the receiver stays at its 1 Hz default.

That costs this vehicle nothing, and the reason is worth stating rather than
assuming:

* The kit **does not sustain 10 Hz without an RTK base anyway.** The 10 Hz I2C
  build asks for a 100 ms interval and still measures `rate=1.0hz`. Asking for a
  rate the hardware will not deliver buys nothing and makes the measured-rate
  line useless as a health check — at 1 Hz it reads 1.0, and any departure is
  real.
* **Position between fixes is the filter's job here**, not the receiver's. That
  is the entire point of fusing an IMU.

So UART gives up a rate this hardware was not going to deliver, and buys a free
I2C bus and one uniform transport for every sensor on the board.

If an RTK base is later standing and >1 Hz genuinely helps, that is an I2C
change. Nothing above
[`gnss_rtk.hpp`](../ugv/src/low_level/modules/ugv_gnss_rtk/include/ugv_gnss_rtk/gnss_rtk.hpp)
changes with it.

---

## The constant that is wrong quietly

`UGV_YAW_RATE_SIGN`, default `-1`.

The MRA02's gyro is right-handed about a z axis that points **up**, so a right
turn — clockwise seen from above — reads *negative*. The filter's heading is
clockwise from north, so it needs the opposite sign.

> **Verify in ten seconds, parked.** Watch the heading in `./scripts/run/module/imu.sh` and
> rotate the vehicle **clockwise**. It must count **up**: 350 → 0 → 10.
> If it counts down, build with `-DUGV_YAW_RATE_SIGN=1`.

Do this on the first drive of any new vehicle. A vehicle with this backwards
drives a mirror image of its real track and **nothing reports a fault**.

The companion constant `UGV_BODY_Y_IS_LEFT` matters less, because GNSS speed
corrects the velocity every second — but getting it wrong sends every cornering
acceleration sideways the wrong way, visible as the fused track cutting *inside*
bends that the raw GNSS track goes round the outside of.

---

## RTK, and reading the two fields that matter

RTK is optional. With no base broadcasting, the rover solves standalone at
quality 1 — metre-level rather than centimetre-level — and reports an accuracy
that says so. The filter weights each fix by that number, so nothing changes in
software when a base station does arrive: the same fix simply pulls harder.

| Quality | Meaning | Accuracy class |
|---|---|---|
| 0 | no fix | — |
| 1 | standalone GPS | HDOP × 2.5 m |
| 2 | DGPS | 1 m |
| **4** | **RTK Fixed** | **2 cm** — the goal |
| 5 | RTK Float | 50 cm |

When the RTK LED stays dark, read the correction age and base id — `run/gps.sh` prints both:

| `base_id` | `corr_age_s` | What it means |
|---|---|---|
| `0` | `0.0` | **No correction has ever arrived.** The rover is solving alone. This is a **base station** problem every time — never a rover or wiring one. |
| set | small, steady | Corrections are flowing. Quality should climb 1 → 5 → 4. |
| set | climbing | The link *was* working and dropped out — range, or the base lost its own fix. |

### Bringing the pair up

1. **Place the base and leave it alone.** Open sky — a roof edge or a tripod in
   the middle of a car park, not a windowsill. Everything the rover reports is
   measured *from it*, so a base placed carelessly gives a precise position of
   the wrong thing.
2. **Power the base first and wait.** It averages its own position before it can
   say anything useful about anyone else's. Treat the rover reaching quality 4 as
   the signal that the base is ready.
3. **Power the rover**, antenna also on open sky, well away from the base's.
4. **Bring the pair up 10–20 m apart** and separate them only after the rover has
   reached quality 4 *once*. Debugging at range cannot distinguish a link that is
   broken from one that is merely long, and it is the most common way to spend a
   day on this.

Float → Fixed is the step that takes patience: Float means corrections are
arriving and the maths is running but the carrier-phase ambiguities are not yet
resolved. Under open sky it usually resolves in a minute or two. If it never
does, it is sky view at one end or distance from the base.

---

## The high-level sensors

Not on the MCU. They reach the compute directly.

| Device | Interface | Notes |
|---|---|---|
| Livox MID-360 | Ethernet | Non-repetitive scan, 360°×59°. **Has its own IMU at 200 Hz** — use *that* for LiDAR-inertial odometry, not the MRA02. See [algorithms §3](algorithms.md). |
| 4 × Arducam IMX900 | USB / MIPI | Global shutter, 2.3 MP. On the Jetson only the front one belongs on the critical path. |
| Starlink Mini Roam | Ethernet | |
| 4G modem | USB / Ethernet | |
| RF 2.4 GHz | to the MCU | The safety operator's radio and the e-stop of last resort. |

### Two IMUs is not redundancy

It is two instruments for two measurements, at two timescales:

* **MID-360's ICM40609, 200 Hz, hardware-synchronised to the scan** — for
  LiDAR-inertial odometry, which needs microsecond alignment between IMU and
  scan.
* **MRA02, 25 Hz, through the MCU** — for the vehicle-level fused fix and for
  carrying heading through a GNSS dropout.

Feeding the MRA02 into a LIO is the wrong instrument at the wrong rate through
the wrong path: 25 Hz, across a UART, through a bridge. It will appear to work
and will quietly degrade the odometry.

---

## Bill of materials

| Part | Model |
|---|---|
| MCU | ST Nucleo-G474RE |
| IMU | Yahboom MRA02-V1.0, 10-axis |
| GNSS rover | DFRobot TEL0171-LoRa (Quectel LC29HDA) |
| GNSS base | DFRobot KIT0198 base (Quectel LC29HBS) |
| GNSS antennas | 2 × L1+L5 |
| LoRa | 2 × pre-paired, ~1.5 km open |
| LiDAR | Livox MID-360 |
| Cameras | 4 × Arducam IMX900 |
| Compute | Jetson Xavier NX **or** DGX Spark |
| Comms | Starlink Mini Roam · 4G modem · RF 2.4 GHz |
