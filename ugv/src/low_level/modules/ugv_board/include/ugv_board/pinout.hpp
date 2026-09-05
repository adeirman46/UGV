/*!
 * @file  pinout.hpp
 * @brief Every wire on this vehicle, in one header, shared by every firmware.
 *
 * There are four PlatformIO projects under `projects/` and they are built
 * separately, flashed separately and debugged separately — but they are bolted
 * into the SAME vehicle, and they must agree about which wire is which. A pin
 * number that appears in four platformio.ini files will eventually disagree with
 * itself, and the symptom is the worst kind: the standalone `imu` project works
 * on the bench and `sensor_hub` reads silence from the same physical module.
 *
 * So the pins live here, once, and every project includes this.
 *
 * Every value is `#ifndef`-guarded, so a second vehicle with a different harness
 * is a build_flags line rather than an edit to tracked source:
 *
 *     [env:rover2]
 *     build_flags = ${env.build_flags} -DUGV_IMU_RX_PIN=PB7
 *
 * ── The harness ──────────────────────────────────────────────────────────────
 *
 *   Board: ST Nucleo-G474RE
 *
 *   ┌──────────────────────┬──────────┬───────────┬─────────────────────────┐
 *   │ Device               │ Bus      │ MCU pins  │ Header                  │
 *   ├──────────────────────┼──────────┼───────────┼─────────────────────────┤
 *   │ DFRobot GNSS-RTK     │ USART1   │ PA9  TX   │ Arduino D8              │
 *   │ rover (TEL0171-LoRa) │          │ PA10 RX   │ Arduino D2              │
 *   │ Yahboom MRA02 IMU    │ USART3   │ PB10 TX   │ Arduino D6              │
 *   │                      │          │ PB11 RX   │ Morpho CN10             │
 *   │ Host computer        │ USART2   │ PA2  TX   │ ST-LINK VCP (USB)       │
 *   │ (Jetson/DGX/laptop)  │          │ PA3  RX   │ soldered, do not rewire │
 *   │ Chassis CAN bus      │ FDCAN1   │ PB8  RX   │ Arduino D15             │
 *   │ (250 kbps, isolated) │          │ PB9  TX   │ Arduino D14             │
 *   │ micro-ROS agent      │ UART4    │ PC10 TX   │ Morpho CN7-1            │
 *   │ (optional, USB-TTL)  │          │ PC11 RX   │ Morpho CN7-2            │
 *   └──────────────────────┴──────────┴───────────┴─────────────────────────┘
 *
 * BOTH sensor pairs CROSS OVER: the module's TX goes to the MCU's RX. Straight-
 * through is the single most common reason a sensor reads as silent, and it
 * looks identical to a dead module from the firmware's side. `diag_uart_probe`
 * exists to tell those two apart without unplugging anything.
 *
 * Only the RX pin of each sensor is strictly required — both modules stream
 * unprompted and neither is ever commanded — so a missing TX wire is not a
 * fault. That is worth knowing before spending an afternoon on one.
 *
 * PB11 is on the Morpho header rather than the Arduino one. Confirm its physical
 * position against your board revision's silkscreen before wiring; the port name
 * is what the firmware uses and is not in doubt, the header position is.
 */
#ifndef UGV_BOARD_PINOUT_HPP
#define UGV_BOARD_PINOUT_HPP

#include <Arduino.h>

/* ─── Host link — USART2, wired to the ST-LINK virtual COM port ──────────────
 * `Serial` on a Nucleo-64 is USART2 on PA2/PA3, soldered to the on-board
 * ST-LINK. It appears on the high-level computer as /dev/ttyACM0 over the SAME
 * USB cable that flashes the board: one cable per vehicle for power, programming
 * and telemetry, which is what makes this plug-in rather than a wiring job.
 *
 * There are no pin macros for it because there is no choice to make.
 */
#ifndef UGV_HOST_BAUD
#define UGV_HOST_BAUD 115200          //!< must equal UGV_LINK_BAUD
#endif

/* ─── GNSS-RTK rover — USART1 ────────────────────────────────────────────────
 *
 *   Rover, Gravity 4-pin      Nucleo-G474RE
 *   ────────────────────      ─────────────────────────
 *   Black   GND        ->     GND
 *   Red     VCC 3.3-5V ->     5V
 *   Green   TX         ->     PA10  USART1_RX   D2     <- CROSSES
 *   Blue    RX         ->     PA9   USART1_TX   D8
 *
 * SET THE SWITCH ON THE ROVER TO UART, NOT I2C. It is sampled at power-up, so
 * move it before applying power, not after. A rover left on I2C answers nothing
 * on these pins and looks exactly like a wiring fault.
 *
 * See modules/ugv_gnss_rtk/include/ugv_gnss_rtk/gnss_rtk.hpp for why UART is the
 * right transport here even though DFRobot's own examples prefer I2C.
 */
#ifndef UGV_GNSS_RX_PIN
#define UGV_GNSS_RX_PIN PA10
#endif
#ifndef UGV_GNSS_TX_PIN
#define UGV_GNSS_TX_PIN PA9
#endif
#ifndef UGV_GNSS_BAUD
#define UGV_GNSS_BAUD 115200          //!< factory default; never send $PAIR864
#endif

/*! Select the LoRa RTK correction backend. OFF by default.
 *
 *  Standalone the receiver reports quality 1 at a couple of metres — enough to
 *  drive to a waypoint, enough to come home, and enough for the filter, which
 *  weights every fix by the accuracy its quality digit stands for. Nothing above
 *  the driver changes when RTK does or does not arrive; the same fix simply
 *  pulls harder.
 *
 *  Turn it on only when a base station is actually standing:
 *      build_flags = ${env.build_flags} -DUGV_GNSS_USE_RTK=1
 */
#ifndef UGV_GNSS_USE_RTK
#define UGV_GNSS_USE_RTK 0
#endif

/* ─── Chassis CAN bus — FDCAN1 ───────────────────────────────────────────────
 *
 *   G474 PB8  FDCAN1_RX   Arduino D15   ->  transceiver RXD
 *   G474 PB9  FDCAN1_TX   Arduino D14   ->  transceiver TXD
 *
 * PA11/PA12 also carry FDCAN1 and are the G474's USB pins; PB8/PB9 keeps USB
 * available for nothing, and both land on the Arduino header.
 *
 * The transceiver must be ISOLATED on a real vehicle. The protocol requires it
 * ("all nodes are isolated by optocouplers; the power supply must also be
 * isolated") and the reason is a 750 V fast-charge path sharing a chassis with
 * your USB cable. See docs/canbus.md.
 *
 * REMOVE THE MODULE'S 120 OHM TERMINATOR. The bus already has two, on the
 * chassis MCU and the instrument. A third drops the pair to 40 ohm and the bus
 * stops — silently, with nothing reporting a fault.
 */
#ifndef UGV_CAN_RX_PIN
#define UGV_CAN_RX_PIN PB8
#endif
#ifndef UGV_CAN_TX_PIN
#define UGV_CAN_TX_PIN PB9
#endif

//! 250 kbps, fixed by the chassis protocol. Not a tuning parameter: a wrong
//! bitrate is total silence, which looks exactly like a broken cable.
#ifndef UGV_CAN_BITRATE
#define UGV_CAN_BITRATE 250000
#endif

/* ─── micro-ROS — UART4 ──────────────────────────────────────────────────────
 *
 *   G474 PC10  UART4_TX   Morpho CN7-1  ->  USB-serial RX
 *   G474 PC11  UART4_RX   Morpho CN7-2  ->  USB-serial TX     (CROSSES)
 *
 * A SEPARATE WIRE from the ASCII protocol, deliberately. XRCE-DDS is binary and
 * framed; `$UGV` lines are text. Sharing one UART would give each parser the
 * other's bytes to treat as corruption, and the ASCII link is precisely what you
 * reach for when micro-ROS is the thing that is broken.
 *
 * Only built into env:sensor_hub_uros. Without it these pins are simply unused.
 */
#ifndef UGV_UROS_TX_PIN
#define UGV_UROS_TX_PIN PC10
#endif
#ifndef UGV_UROS_RX_PIN
#define UGV_UROS_RX_PIN PC11
#endif

//! 115200 both ends. The agent must be started with the same rate; a mismatch
//! is not garbled data but total silence, because XRCE-DDS drops every frame
//! whose CRC fails and says nothing.
#ifndef UGV_UROS_BAUD
#define UGV_UROS_BAUD 115200
#endif

/* ─── Yahboom MRA02 10-axis IMU — USART3 ─────────────────────────────────────
 *
 *   MRA02                     Nucleo-G474RE
 *   ─────                     ─────────────────────────
 *   GND                ->     GND     (must be common with the GNSS's)
 *   VCC 3.3-5V         ->     5V
 *   TX                 ->     PB11  USART3_RX   Morpho CN10   <- CROSSES
 *   RX                 ->     PB10  USART3_TX   D6            (optional)
 *
 * 25 Hz on factory settings, 115200 8N1. Nothing ever commands it.
 */
#ifndef UGV_IMU_RX_PIN
#define UGV_IMU_RX_PIN PB11
#endif
#ifndef UGV_IMU_TX_PIN
#define UGV_IMU_TX_PIN PB10
#endif
#ifndef UGV_IMU_BAUD
#define UGV_IMU_BAUD 115200
#endif

/* ─── Mounting ───────────────────────────────────────────────────────────────
 * How the IMU is bolted in. See modules/ugv_imu_mra02/include/ugv_imu_mra02/
 * imu_transform.hpp — UGV_YAW_RATE_SIGN is the constant that is wrong QUIETLY,
 * and the ten-second parked check for it is documented there.
 */
#ifndef UGV_YAW_RATE_SIGN
#define UGV_YAW_RATE_SIGN (-1.0)
#endif
#ifndef UGV_BODY_Y_IS_LEFT
#define UGV_BODY_Y_IS_LEFT 1
#endif

#endif  // UGV_BOARD_PINOUT_HPP
