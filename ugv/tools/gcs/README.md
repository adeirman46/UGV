# The operator console (GCS)

The desktop console for the UGV: an HTML / CSS / JS page ([`web/`](web/), Leaflet map) in a Qt WebEngine window
([`ugv_gcs.py`](ugv_gcs.py)). It talks to the vehicle's DGX over **rosbridge** (`ws://<vehicle>:9090`).

```bash
./scripts/run/operate/gcs.sh                   # the whole vehicle (autonomy.sh) + this console
./scripts/run/operate/gcs.sh --teleop          # lighter: drive, missions, front camera, V6X, rosbridge
./scripts/run/operate/gcs.sh --console         # this console alone; the vehicle side already runs here
./scripts/run/operate/gcs.sh --host 100.x.y.z  # this console alone, for a vehicle running elsewhere
./scripts/run/operate/gcs.sh --help            # everything else (--fullscreen, --mode, --joystick, --no-vlm ...)
```

The first run sets up `.venv` here (PySide6 + Qt WebEngine, ~250 MB, no sudo; the few Ubuntu libraries Qt
WebEngine needs are unpacked into it if the machine lacks them). Later runs start straight away. The vehicle side
runs in the container with its output in `~/.cache/ugv/gcs/vehicle.log`. Closing the console window, or Ctrl-C,
stops what `gcs.sh` started, and the drive Teensy gives the tracks back to the remote.

Anything with no data from the vehicle shows `-`. The map opens at PT Pindad, Bandung, until the vehicle has a GPS
fix.

## What it does

**The link**, `4G | STARLINK`. 4G and Starlink are the vehicle's internet (the gateway switch,
[`ugv/tools/network/gateway_switcher.py`](../network/gateway_switcher.py), UDP 5005): this console drives over it.
The green dot marks the one in use, as the switcher reports it every 3 s, so a failover it makes by itself shows
here too, with a message. A 4G chosen here stays until it is changed here (no automatic return to Starlink).
The status pill's sheet says which one is in use, whether by hand or automatically, and whether the other one has
internet. `--gateway-host` if the switcher runs on another machine than the vehicle's DGX. The lit button is what
the console drives over right now. Changing it asks first (slide to confirm). The remote's own **2.4 GHz** radio is
the **Remote** button on the left (teleoperation, since 2026-12-15; the 2.4 GHz button beside Starlink is gone): the
remote drives, exactly as `sbus_to_uart` passes it to the UGV, the sticks on the screen show its sticks live (blue),
and Remote is lit while it drives. With the `auto_teensy` firmware there is no remote: the vehicle holds. The sticks'
labels carry no channel numbers (CH1-CH4, SC) any more.

**Three modes**, next to it; changing mode asks first too:

| | |
|---|---|
| **TELEOPERATION** | the camera full screen and two sticks. Gear D or R: the left stick is the throttle (up from the middle only), the right one the steering. Gear N pivots, the sticks swapped: the left one turns it (left / right), the right one is how fast (up only). The gear switch D / N / R sits between the sticks on a desktop, in the top-right corner on a phone or tablet. Keys: `W` throttle, `A` `D` steer, `Q` `E` pivot, `1` `2` `3` = D N R; or a gamepad, or the TX16S on USB. On a slow link the camera slows down (down to one frame every 2 s, and one step more while a stick is held) so the commands and the vehicle's state go first. Hold / Remote (the remote's 2.4 GHz radio) on the left |
| **AUTONOMOUS** | the map full screen and the **MISSION** panel: click points, *Plan route*, *Start mission*. Each stretch follows OpenStreetMap roads where they exist (blue, a waypoint at every junction and turn), and the vehicle's own off-road planner where they don't (dashed amber). Start / Pause, Home, Stop on the left. The sticks and the gear switch are here too, to take over (**Override**, below); with the panel open the right stick sits left of it, and while a mission runs the panel shows the TO GO / WAYPOINT / ON / ETA readouts. The panel hides to the right edge (`›`, or `M`); then the sticks take their corners and the camera buttons show as in teleoperation, and a MISSION tab brings it back (above the right stick and its horn circle; under the gear switch on a phone). No road-type legend over the map (the left stick covered it); the panel has one, except on a phone |
| **DRONE** | the drone cockpit (Reverse-Engineer-Drone-SJRC-F22S2) here: the sticks fly a drone, not the UGV. **D1 / D2** in the toolbar (in place of the link switch) picks the drone; **SWARM** flies both together. Below: [DRONE mode](#drone-mode) |

Top right: GNSS accuracy (CUAV V6X + NEO 3 Pro), the UGV's gear and speed, its battery, link delay, clock,
settings, **E-STOP**. Speed, gear (F / N / B / L) and battery are the UGV's own dashboard, read off its RS485 bus
the way `RE.py live` decodes it (`ugv_vehicle_bus`, `/ugv/vehicle/status`); without it the speed is the GNSS one
and gear and battery show `-`. Battery turns amber at 35 % and red at 20 %; a dashboard error (`ERROR05` ...),
`LOCK`, a low battery or a silent bus show as warnings under the heading tape. The status pill says who drives and
why; click it for the details (the dashboard's mileage and lock, the internet link) and to give control back to
the remote.

The round button at the top left switches camera (`C`): **front** (the CCTV IP camera on the rear hoop, looking
forward over the vehicle), **rear** (the rear IP camera), **zoom** (the zoom camera) and **imx900** (the autonomy
camera itself, `--camera-topic`); SAM 3.1's terrain risk over the IMX900 is in the settings (Camera, Source). On the
phone (the APK, or a phone's browser) the IP cameras come as their own H.264 over WebRTC: MediaMTX on the vehicle
relays them untouched (`scripts/run/module/video_relay.sh`, started by `autonomy.sh`; ports 8889 and 8189), 20-30 fps
in 1.1-1.6 Mbit/s, on a connection of its own, not in front of the sticks. This desktop window cannot play H.264
(Qt WebEngine), and the phone falls back too (on a round trip over 1 s, or when WebRTC fails, trying again 30 s
later): there the IP cameras are decoded on the DGX and sent as JPEG like the rest (`ugv_camera/ipcams.launch.py`,
cameras `cctv`, `rear` and `zoom`), each opened only while it is shown, so the first frame takes a few seconds. The
settings' "Video as H.264" turns WebRTC off. The Dahua cameras' logins go in
`ugv/src/high_level/sensing/ugv_camera/config/ipcams.local.yaml` (not in git). They are on 192.168.8.x on the DGX's
Ethernet port, so the DGX needs an address there (192.168.8.150/24 in its `pindad-bridge` profile) or the gateway
switcher's routes; `ipcams.yaml` says how. The camera buttons change only which camera is shown. The small window at the bottom swaps
camera and map.

## DRONE mode

The drones fly from the DGX: the drone link runs beside the UGV's stack: `autonomy.sh` starts it (so the boot
service does, and `gcs.sh`; `--no-drones` leaves it out), or by hand **`./scripts/run/module/drone_link.sh --background`**. It runs the drone ground station
(`~/Reverse-Engineer-Drone-SJRC-F22S2/dgx-spark`, `pindad_gcs --serve`, its window left out) on the drones' USB bridges
(ESP32-P4: drone 1 at 192.168.50.2, drone 2 at 192.168.50.4, on the DGX's Ethernet) and serves this console on
`ws://<DGX>:9092/ws`, over Tailscale like rosbridge: the phone or tablet flies the drone wherever it is, not only
next to the remote. Only the DGX itself and its Tailscale network may connect (and, from a browser, only this
console's own pages); `--status`, `--stop`, `--sim` (two simulated drones, no hardware). A bridge serves one ground
station at a time: while the drone link runs, the drone window on the DGX's desktop (`run-gui.sh`) cannot have the
same drone. If the drone link ends by itself it is started again within seconds; meanwhile the drone hovers.

| | |
|---|---|
| **Sticks** | Mode 2: left = throttle (climb, descend) and yaw (turn), right = pitch (forward, back) and roll (sideways); Mode 1 and the sensitivity in the settings. Centre = it holds its height (and, in GPS mode, its position). They go to the drone at least every 0.1 s while held; the drone uses them for 0.4 s and then hovers, so a link that drops leaves it hovering. Released, or another drone picked: centred at once |
| **Left** | **Take off** / **Land**, **Home** (return to the take-off point), **Stop** (ends a mission or the way home: it hovers; at most once every 4 s, never the 3 s press that switches GPS to attitude mode). Slide to confirm, with the drone's own reasons when it will not start (compass, GPS, battery, a no-fly block) |
| **Right** | photo (the drone's SD card, a copy on the DGX), **record** (the SD card, an MP4 on the DGX and, if on, the flight log for the map), the gimbal (hold ▲ ▼) and turning (hold ◀ ▶) |
| **Camera** | the drone's camera big, its horizon over it; the second small window shows the UGV's camera: a tap swaps them (or the camera buttons: DRONE, FRONT, REAR, ZOOM, IMX900). On a phone the drone's picture is H.264 over WebRTC: the drone link decodes the drone's H.265 and encodes it again on the GPU (NVDEC, NVENC, ~1.5 Mbit/s), MediaMTX (`video_relay.sh`, which `drone_link.sh` starts) hands it on, `http://<DGX>:8889/drone1/whep`. Elsewhere (this desktop window), on a slow link or if that fails: small JPEGs from the drone link, the next one asked for when one has arrived (never a queue in front of the sticks) |
| **Map** | **D1** (blue), **D2** (pink) and the **UGV** (green), each named, in every mode; the drone flown's home (blue H), the way home and its distance, its trail. A tap on the big map: **Fly here** |
| **PLAN** | the drone's waypoint mission (the toolbar's PLAN): up to 16 waypoints, tap to add, drag to move, altitude / speed / hover, the trip with the way home and a battery check, place search; *Upload & fly* climbs to the altitude first. The sticks go meanwhile (the drone hovers) |
| **SWARM** | both drones: take off / land / home / stop both on the left; pick Up, Down, Left or Right, *Start*: both move that way until *Stop*. The drone link stops both by itself if one has no live data, is not flying, returns home, has a critical battery, or its sticks move |
| **UGV** | not driven in this mode: DRONE asks it to HOLD if this console drove it (TELEOP, an override), AUTO keeps its mission; its sticks get "at rest" whatever is touched, the keys and a gamepad drive nothing. Back to TELEOP or AUTO with a drone in the air: it says so (the drone keeps hovering) |
| **E-STOP** | in DRONE it stops the UGV as always and makes the drones hover (Stop both) |
| **Settings › Drone** | the drone link's port; **Flight log with each video**: on, Record also keeps the drone's position, height, heading and gimbal with the video (one zip on the DGX, `~/Pindad UGV-UAV/Drone N/Flights`, for `mapping/map.sh`), off, the video only; live video on / off; stick mode and sensitivity; the drone's flight limits (max altitude, max distance, return-home altitude); clearing a no-fly block; find my drone (beep); start motors; the drone link's log |

**`D1 · no remote`**: the drone link reaches the drone's bridge, but the bridge has no remote on its USB (its own
log, the board's "UART" port at 115200, says `remote=waiting`; opening that port restarts the board). Switch the
remote on; its cable goes into the ESP32-P4's bottom-left USB-A socket through the OTG adapter, jumper H3 off (the
high-speed firmware; `~/Reverse-Engineer-Drone-SJRC-F22S2/bridge/README.md`). It connects by itself.
**`D2 · no bridge`**: nothing answers at the bridge's address (192.168.50.4 for drone 2) on the DGX's Ethernet.

The status pill shows the drone flown (`D1 · Flying · GPS`) and opens its flight-mode sheet (GPS / attitude,
normal / sport as its remote sets them, the link, the bridge, the video). The toolbar's numbers are the drone's:
satellites, battery, its remote's battery, flight time, and the drone link's round trip. The bottom row: ALT,
DIST, H.SPD, V.SPD (on a phone under the heading tape).

**Camera windows** (Settings › Camera, since 2026-12-16): how many cameras stream at once. **1**, the default: the
big picture only, the map in the small window (the lightest on the link: with the rear window on all the time the
console lagged). **2**: + a small window with the **rear** camera (the front one while the rear one is big). **3**: +
one more (the zoom camera, or the next one not already shown; beside an open mission panel on a phone or tablet
there is room for two). A tap on a small window shows its camera big. Each gives way to the big picture and to the
sticks: H.264 when the phone plays it and the link is good, else a JPEG every 0.5-2 s, and nothing on a link slower
than 1 s ("SLOW LINK · PAUSED"); a window that is not shown streams nothing.

**Heading calibration** (AUTONOMOUS, required before the vehicle drives itself; since 2026-12-17). Until it is done,
an amber **CALIBRATE** sits under the UGV on the map, a warning under the heading tape says so (tap it), Start has an
amber `!`, and the mission panel's Heading row has a **Calibrate** button; Start, Resume and Home open the calibration
instead of starting. It shows a ring round the UGV (the map moves to put the UGV in the space left of the card; the
camera window stays, to see where the front points): the **amber arrow** is what the operator sets, the green mark
what the compass reads now. Turn the arrow to where the UGV's front really points: drag round the ring, or tap a spot
straight ahead of the UGV on the map (a road it faces, say), then −5° −1° +1° +5°, or **compass** (back to the
compass's own). **Calibrate** sends that true heading on `/ugv/fcu/mag_cal_yaw`: `ugv_fcu` calibrates the V6X's
compass to it (PX4's fixed-heading calibration: needs a GPS fix and the V6X disarmed), and the mission node checks
that the heading then reads it (within 10° for 1.5 s, within 30 s). DONE closes the card; FAILED says why (the V6X's
own words, such as "GPS required for mag quick cal", or "the compass still reads 157°, not 108°") and Try again.
Refused while a mission runs, during an override, or with the UGV moving. It lasts until the vehicle's stack
restarts (`heading_cal_valid_s` in `mission.yaml` to make it shorter); the small compass under the UGV does it again.
The vehicle itself refuses start, resume and rth without it (`require_heading_cal`), so a console with an older APK
cannot skip it. With an older mission node (no `heading_cal` in its status) this console checks the heading itself
and keeps that for 6 hours.

**Clear the trail** (the eraser among the map buttons; in AUTONOMOUS on a phone, among the mission panel's tools):
the path driven goes from the map and draws again from there, from the vehicle's position (kept across a reload).
On this console only: the vehicle keeps its whole trail, and Home still drives back along it. In DRONE mode the
drone's trail goes as well.

**The remote over Ethernet** (`auto_rf_teensy*.cpp` on the drive Teensy): "Remote radio lost" says why, from what the
front Teensy reports (ugv_drive passes it on as `teensy.rf`): no Ethernet link at the front, no packets from the rear
Teensy at the front, or the rear Teensy hears no TX16S; the status sheet's Remote radio row shows the link, the
packets and the rear Teensy's state.

**The horn.** Two see-through red circles, one by each stick (beside each on its inner side on a phone or
tablet, above each on a desktop): it sounds only while **both** are held, two thumbs, so a stray touch does not
sound it. One held alone lights up and the other pulses. `H` held sounds it too (a mouse cannot hold both; it
says so). See-through so the camera shows through them. It sends `/ugv/horn` (`std_msgs/Bool`), `true` every
0.2 s while sounding and `false` at the release. Nothing on the vehicle sounds it yet
(2026-12-15): whatever drives the horn should switch it off 0.5 s after the last `true`, so a link that drops
mid-press does not leave it on.

**The zoom camera's lens.** With ZOOM shown big, the buttons on the right edge move its lens while held: zoom
**IN** / **OUT**, **1×** (all the way out), focus **NEAR** / **FAR**; or the keys `+` `−` `0` `[` `]`, or the mouse
wheel over the picture. The camera reports no zoom position and has one zoom speed (wide to tele in ~5 s); it shows
the factor in the picture (`AF 13X`). NEAR / FAR switch it to manual focus (`MF`) until the next zoom, which gives
back its autofocus. A held button goes to the vehicle every 0.2 s (`/ugv/cam/zoom/ptz/command`); silent for 1 s
(the link dropped), the lens stops. The DGX drives it over ONVIF with its factory login (`ptz: true` in
`ipcams.yaml`; [`ugv/tools/zoom_camera/zoom_control.py`](../zoom_camera/zoom_control.py)). "No zoom control" under
the heading tape: the camera node on the vehicle predates this, restart `ipcams.sh` there.

**Safety.** The remote is always the safety pilot. The vehicle hands the drive to this console (or to autonomy) only
while the remote is on, its gear switch at N and its sticks at rest, and takes it back the moment one moves.
`Space` is E-STOP anywhere in the window; releasing it is slide-to-confirm, and the vehicle then holds.
Teleoperation commands (`/ugv/drive/sticks`) go out at 10 Hz, zeros included: if they stop, the vehicle stops.

**Several consoles at once: D (driver) and S (subscriber)** (a phone and a tablet, say; since 2026-12-17). The
switch at the top left. **Every console starts as S**: it shows the cameras, the map, the readouts and, in
TELEOPERATION, the driver's sticks live (dimmed), and sends nothing that moves the vehicle: no sticks, modes,
missions or route points, horn, zoom lens, 4G / Starlink switch, heading calibration or drone commands (a tap says
why). Its TELEOPERATION / AUTONOMOUS / DRONE buttons change only its own view, without asking. **D** asks the vehicle
to make this console the driver: granted only while no other console is (the amber dot on D: one is; the status
sheet's "Driver (D)" row and the "S · watching" chip name it). The driver says it is there every second; it stops
being the driver when its operator taps **S** (in TELEOPERATION, after a slide: the vehicle holds; a mission in AUTO
goes on), or after 5 s without a word from it (its link dropped, the app closed: in MANUAL the vehicle holds). Then
any S can be D. If the vehicle gave the drive to another console meanwhile, this one says so and is S again. The
vehicle enforces it (`ugv_drive/driver_lock.py`, `require_driver` in `drive.yaml`): it takes sticks only from the
driver (their `src`), MANUAL only while there is one, and the mission node takes commands only from it, so an older
app on another device cannot drive or change the mission either. With a drive node from before, the consoles keep it
among themselves (each other's beats on `/ugv/drive/driver`).
- **The E-STOP**: any console presses it, S as well; only the driver releases it (slide). It goes out until the
  vehicle's state shows it, then no more (the drive node holds it until a release). Every console follows the
  vehicle's E-STOP: pressed on one, all show E-STOP ON; released by the driver, it is off on all. Before this, a console sent E-STOP every 0.5 s for as long as it was on:
  a phone left with its E-STOP on kept the vehicle locked for every other console, every mode refused. An older app
  that still does it is named in a message.
- Update the app on every device: an older app still sends zeros, and its E-STOP, the old way.
The topics: [docs/missions.md](../../../docs/missions.md#topics).

**Multitouch (phone, tablet).** Every control works while a thumb holds a stick: both sticks at once, and the gear
switch, the E-STOP, the horn and any other button with another finger. Chrome and the Android WebView make no click
of a tap while another finger is down, which left every button dead while a stick was held; the console now makes
the click itself, for every finger, and the gear switch, the E-STOP and the horn act at the touch itself, as a
switch does. The console never pans or zooms; a long press is not "save image".

**Override (AUTONOMOUS).** The operator takes the drive from the autonomy with the sticks on the screen, at once
and without a question: a stick moved past 15 % (a bare touch is not enough), a gear tapped, a drive key (`W` `A`
`D` `Q` `E`, `1` `2` `3`) or a gamepad past 25 %. The drive goes to MANUAL, the mission is told to wait, the
camera becomes the big picture, and the **OVERRIDE** bar shows at the bottom (how long, and the mission's
waypoint). While the autonomy drives, the console's gear switch follows the vehicle's gear, so the sticks take
over in the gear it is in; a gear tapped with the sticks at rest takes over and stops. **RESUME AUTO** (slide to
confirm) gives the drive back, and asks why: *Wrong path*, *Obstacle*, *Bad ground*, *Off the road*, *Stuck*,
*Other*, and a note. The mission goes on from where the vehicle is now.

Each override is kept on the vehicle to learn from (`override_recorder_node.py`, started with the mission):
`outputs/overrides/<time>_<id>/` holds the vision overlay (the road it found and the path it planned) and the
camera in the 5 s before, the top-down view, the camera again when the drive went back, the paths the autonomy had,
and the track the operator drove instead (`track.csv`: pose, GPS, speed, what went to the Teensy, 5 times a
second). `outputs/overrides/LOG.md` has one row per override: when, where, why, what the autonomy was doing (road
or off-road, waypoint, camera path / GPS route / LiDAR way out), what the operator drove, and a **Fix** column for
the cause and its cure once they are known. The console says when one has been kept.

| Edge case | What happens |
|---|---|
| A thumb rests on a stick by accident | Nothing: it takes a move past 15 % (a gamepad: 25 %) |
| The mission asks for HOLD just after the console asked for MANUAL (a race: the sticks would go dead) | The console sends the mission `override`: it pauses **without** asking for HOLD. The mission never asks for HOLD unless the drive is in AUTO |
| Takeover while the mission is still starting (locating) | The start is called off (paused); Start again when ready |
| The vehicle in D, the console's gear switch at N | The console's gear follows the vehicle's while AUTO drives: the throttle takes over in D, not as a pivot |
| A stick still held when RESUME is slid | It does nothing in AUTO, and cannot take over again until every stick is back at rest |
| The drive still shows MANUAL for a moment after RESUME | AUTO is expected for 4 s: not taken for a new override |
| The link drops during an override | The sticks stop arriving: the drive stops by itself after 0.5 s. The mission stays paused; nothing resumes on its own. With the link back, the console still drives |
| The console reloads (or another one opens) during an override | It finds the drive in MANUAL in AUTONOMOUS and shows the OVERRIDE bar again; its reason and end go to the override still open on the vehicle |
| No word from the console (an older one; the mode changed another way) | The drive going AUTO → MANUAL during a mission is kept as an override all the same (trigger `drive`), ended when the drive leaves MANUAL |
| E-STOP during an override | Everything stops; the override is kept, ended by `E-STOP` |
| TELEOPERATION chosen during an override | The override ends there; the console keeps driving, the mission stays paused |
| A mission node from before 2026-12-15 (no `override`) | It waits in RUNNING for AUTO; RESUME AUTO asks for AUTO itself (the stuck timer is not reset then) |
| A transmitter on USB whose gear switch is not where the vehicle's gear is | In autonomous only a move of the switch takes over, not its position |
| The vehicle's stack built before the recorder (no `override_recorder_node.py` installed) | The mission still starts; it says overrides are not kept. `./scripts/ugv.sh build ugv_mission` |

**On a phone, from anywhere.** As an app: `dist/pindad_ugv_gcs.apk` (installing it: the top-level README, "The
console on a phone (APK)"; rebuilding it: `python3 ugv/tools/android/build_gcs_apk.py`). Or the same page in the
phone's browser over Tailscale (the phone signed in to the same Tailscale account): `./scripts/run/operate/gcs_phone.sh`
on the DGX serves it on the DGX's Tailscale address only, and prints the address to open,
`http://100.x:8090/?host=100.x`; the page talks to rosbridge on that same address. Held sideways it is the console
without what a phone has no room for (the stick readouts; the 4G / Starlink buttons become icons, and
switch over HTTP 5006 to the gateway switcher, as there is no UDP in a page); held upright it asks to be turned,
and keeps an E-STOP.

## Files

| | |
|---|---|
| [`ugv_gcs.py`](ugv_gcs.py) | the Qt window: loads `web/`, and adds what a page cannot do (the gateway switch and its state, UDP; the gamepad / TX16S on `/dev/input/js*`; the command line) |
| [`gamepad.py`](gamepad.py) | the Linux joystick API, read without extra packages |
| [`web/`](web/) | the console itself: `index.html`, `app.js`, `app.css`, Leaflet vendored in `web/leaflet/` |
| [`override_recorder_node.py`](../../src/high_level/navigation/ugv_mission/scripts/override_recorder_node.py) | on the vehicle (`ugv_mission`): keeps each override in `outputs/overrides/` ([`override_log.py`](../../src/high_level/navigation/ugv_mission/ugv_mission/override_log.py): the folder's layout) |
| [`requirements.txt`](requirements.txt) | PySide6 with Qt WebEngine (its own wheel on aarch64, the DGX Spark) |
| [`web/drone.js`](web/drone.js) | DRONE mode: the drone link (`ws://<DGX>:9092/ws`), the drones' sticks, flight, camera, PLAN, SWARM, the drones on the map |
| [`test/`](test/) | the console in headless Chrome on a fake vehicle and fake drones (no network): real multi-finger touches, the override, the horn, the rear window, no overlaps at phone / tablet / desktop sizes (873 x 394: the Redmi's), the mission panel fitting a phone. `python3 ugv/tools/gcs/test/run_tests.py`, `probe_panel.py`, `probe_map_keys.py` (needs `google-chrome`) |

There is no build step: edit `web/`, close the console (`Ctrl+Q`) and run `gcs.sh` again. `F11` toggles full
screen.
