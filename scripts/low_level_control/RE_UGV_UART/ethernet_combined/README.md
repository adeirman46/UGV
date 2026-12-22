# ethernet_combined: two Teensy 4.1, the RF remote over Ethernet

```
BAYCKRC receiver --S.Bus--> [REAR Teensy] ==Ethernet==+                 +==> [FRONT Teensy] pin 8 (TX2) --UART--> UGV controller
                                                      |                 |          ^
                                          [the vehicle's switch, TP-Link TL-SG1016DE]   DGX --USB (UGV-DRIVE)
                                                      |    |    |
                                                    DGX  CUAV V6X  LiDAR, cameras
```

**Now in `../src/`** (since 2026-12-22): `auto_rf_teensy.cpp` + `usb_names.c` (2026-12-16 to 22: the safe one), so
the DGX's boot service puts it on the front Teensy at its next start. Back to one Teensy, no remote: `../combined/`
into `../src/` again.

| | front: the drive Teensy (UGV controller, DGX USB) | rear: at the remote's receiver |
|---|---|---|
| normal | `front/auto_rf_teensy.cpp` (auto_teensy.cpp, but the console's sticks at full throttle and pivot power, not 30 %) | `rear/sbus_to_ethernet.cpp` (sbus_to_uart.cpp, every cap 100 %) |
| safe | `front/auto_rf_teensy_safe.cpp` (auto_teensy_safe.cpp) | `rear/sbus_to_ethernet_safe.cpp` (sbus_to_uart_safe.cpp, 10 %) |

The front's build limits the DGX, the rear's build limits the remote: pick both safe or both normal. The rear's limit
shows in the drive status as `lim` (10: the safe build, 100: the normal one).

Speed with the normal front build (2026-12-22): the console's sticks (TELEOPERATION) up to full throttle, and in N
full pivot power (rotation speed, rising 50 %/s as on the remote; at 30 % the pivot stalled), as the remote. The app's
Settings › Throttle scale (default 100 %) comes before it. **At most 30 km/h** (`MANUAL_MAX_KMH`), the console's
sticks and the remote alike: over it, by the speed the DGX sends (`M`), the throttle's ceiling comes down (10 % of
full a second per km/h over), and goes back up 10 %/s once under 29 km/h; the ST line's `vmax` and `gcap` (the
console's SPEED CAP). A wrong speed (a GNSS jump by a building) must not hold the UGV back: the speed it goes by rises
at most 8 km/h per second, the ceiling never goes under 30 %, and `odom_node` takes a speed above 14.4 km/h only if the
UGV's dashboard is within 10 km/h of it. With the DGX off, or no speed, there is no km/h limit. The remote's own % cap
is the rear's build: `sbus_to_ethernet_safe` 10 % (`lim=10`), `sbus_to_ethernet` 100 %.

Measured 2026-12-22 on the flat, forward: 30 % throttle = 5.5 km/h (the old cap, which felt like "limited to 5 km/h");
the dashboard has shown 20 km/h under the original remote, so full throttle is likely about 18-20 km/h. AUTONOMOUS is limited on the DGX, not here:
`ugv_drive/config/drive.yaml` `max_kmh` (5) and Nav2's `vx_max` / `desired_linear_vel`
(`ugv_navigation/config/nav2.yaml`); this firmware still stops autonomy at 8 km/h and 50 % throttle under the PID
(`MAX_KMH`, `OUT_MAX_PCT`), a ceiling should the speed reading go wrong.

**Who drives**
- DGX off, or `ugv_drive` not running: the remote.
- DGX on: the DGX (exactly `auto_teensy*.cpp`).
- DGX on, the console's **Remote** button: the remote again, over its own 2.4 GHz radio; the video and the rest stay on
  4G / Starlink. TELEOPERATION, AUTONOMOUS or HOLD give the drive back to the DGX.

Every hand-over starts from stop. The remote gets through only after its gear switch at N and both speed sticks at
stop for 2 s, however its sticks were left; the same after the Ethernet cable or the rear Teensy drops out (the UGV
gets the radio-lost frame within 100 ms) and after an E-STOP.

**Flash the front** (as `combined/`): copy ONE of the two `front/*.cpp` and `front/usb_names.c` into `../src/` (nothing
else there), then `pio run -t upload`, or reboot the DGX (its boot service flashes `src/`). The boot service flashes
only while the front Teensy is the ONE Teensy on the DGX's USB: the upload reboots whichever Teensy it finds first,
so with the rear one on USB too it flashes nothing and says so (`journalctl -u ugv-autonomy`).

**Flash the rear** from its own project, never through `../src/` (the boot service would flash it onto the front
Teensy). Only the rear Teensy on USB (a laptop, or the DGX with the front Teensy unplugged), from `RE_UGV_UART`:

```
pio run -d ethernet_combined/rear -e sbus_to_ethernet_safe -t upload    # or -e sbus_to_ethernet
```

**Wiring.** Both are Teensy 4.1 with the Ethernet kit (the MagJack on the 6-pin header). Both Ethernet ports go into
the vehicle's switch (TP-Link TL-SG1016DE), with the DGX, the V6X, the LiDAR and the cameras; one cable straight
between the two Teensys works the same. Front 192.168.77.2, rear 192.168.77.3, UDP port 7700: a network of their own
that nothing else on the switch uses. The rear's packets (45 a second, 63 bytes, broadcast) reach every port and the
others drop them; the front only listens and never answers anything. The switch as it comes (every port in VLAN 1)
is right; with VLANs set up on it, the two Teensys' ports must share one. Rear: receiver S.Bus to pin 0, GND shared,
5 V on VIN. Front: pin 8 and GND to the UGV controller, USB to the DGX, as before.

**Tests on a PC** (from `RE_UGV_UART`; `scripts/ugv.sh test` runs them all and checks these copies are the tested ones):

```
g++ -std=c++17 -Wall -Wextra alt_codes/auto_rf_teensy_safe/test_auto_rf_teensy_safe.cpp -o /tmp/t && /tmp/t
g++ -std=c++17 -Wall -Wextra alt_codes/sbus_to_ethernet_safe/test_sbus_to_ethernet_safe.cpp -o /tmp/t && /tmp/t
```

Each file's header has the details: the packet, the status line, the LEDs, a first test on blocks.
