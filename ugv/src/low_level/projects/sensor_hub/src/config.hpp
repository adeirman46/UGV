/*!
 * @file  config.hpp
 * @brief Every physical assumption this firmware makes, in one file.
 *
 * PINS AND MOUNTING ARE NOT HERE. They are shared with the other three firmware
 * projects on this vehicle and live in modules/ugv_board/include/ugv_board/
 * pinout.hpp — a pin number that appears in two places will eventually
 * disagree with itself, and the symptom is the standalone `imu` project
 * working on the bench while `sensor_hub` reads silence from the same module.

 * What remains here is what only this firmware has an opinion about: how often
 * it publishes, and how long it waits before calling a sensor lost.
 *
 * Every value is `#ifndef`-guarded, like the pinout, so a variant is a
 * build_flags line rather than an edit to tracked source.
 */
#ifndef UGV_SENSOR_HUB_CONFIG_HPP
#define UGV_SENSOR_HUB_CONFIG_HPP

#include <Arduino.h>

#include "ugv_board/pinout.hpp"

/* ─── Rates ──────────────────────────────────────────────────────────────────
 * The IMU sets the pace at 25 Hz and the fused solution is published on its
 * arrival, so $UGVFUS is 25 Hz and needs no timer of its own. Raw sentences are
 * decimated because the host does not need every one, and a link that is 5%
 * loaded stays 5% loaded when something goes wrong and the status path gets
 * chatty.
 */
#ifndef UGV_PUBLISH_RAW_IMU
#define UGV_PUBLISH_RAW_IMU 1         //!< $UGVIMU at full IMU rate
#endif
#ifndef UGV_STATUS_PERIOD_MS
#define UGV_STATUS_PERIOD_MS 1000
#endif

/*! With no IMU sample for this long, step the filter on a plain constant-
 *  velocity model so the position keeps moving rather than freezing at the last
 *  fix. A frozen position is worse than a coasting one: it looks correct. */
#ifndef UGV_COAST_PERIOD_MS
#define UGV_COAST_PERIOD_MS 100
#endif

/*! Silence longer than this starts an IMU baud sweep. Ten missed samples at
 *  25 Hz — long enough not to trigger on a dropped frame, short enough that a
 *  module knocked loose is reported inside half a second. */
#ifndef UGV_IMU_SILENT_MS
#define UGV_IMU_SILENT_MS 400
#endif

/* ─── Safety ─────────────────────────────────────────────────────────────────
 * (UGV_CMD_TIMEOUT_MS used to live in ugv_link/protocol.h, because it was part of the
 * contract with the host rather than a property of this board: the host must
 * know the deadline it is being held to. It is not overridable here on purpose.
 */

/* ─── The command timeout ────────────────────────────────────────────────────
 *
 * A SAFETY parameter, not a tuning one. The MCU brakes to a stop and latches
 * `link-timeout` if no /cmd_vel arrives within this window.
 *
 * A host that crashes, a USB cable that falls out, an agent that is restarted
 * and a container being rebuilt all look IDENTICAL from the board's side, and
 * all four must stop the vehicle rather than let the last commanded velocity
 * run on for ever. That is also why closing a teleop window stops the vehicle:
 * it is the same event.
 *
 * 300 ms is three missed commands at the 10 Hz minimum. Raising it raises how
 * far the vehicle travels after its supervisor disappears — at 3 m/s, every
 * 100 ms is 30 cm.
 */
#ifndef UGV_CMD_TIMEOUT_MS
#define UGV_CMD_TIMEOUT_MS 300
#endif

#endif  // UGV_SENSOR_HUB_CONFIG_HPP
