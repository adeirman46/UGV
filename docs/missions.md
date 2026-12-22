# Autonomous missions: from a point on the map to the tracks

How the vehicle drives itself to GPS points, on roads and off them, and how an
operator stays in charge. The perception and map stages (A–D) are in
[autonomy.md](autonomy.md); this page is what sits on top of them.

```
 operator console (ugv/tools/gcs, ./scripts/run/operate/gcs.sh)
        │  ws://<dgx>:9090  rosbridge
        ▼
 ugv_mission ── route: OSM roads, or off-road A* ── the route ahead, as a path ──► Nav2 follow_path (MPPI)
                                                                                 │ /cmd_vel
 console's remote ── /ugv/drive/sticks ─────────────────────────────┐            ▼
                                                                    └──► ugv_drive ── USB ──► RE_UGV_UART/combined ── UART ──► UGV controller
                                                                                                    ▲
                                                     RC transmitter ── BAYCKRC receiver ── S.Bus ───┘   (always wins)
```

## What changed from the plan (UGV_VLM_Navigation_Plan.pdf)

| The plan | Here | Why |
|---|---|---|
| DGX → MAVROS → V6X OFFBOARD → S.Bus → Teensy | DGX → USB → **RE_UGV_UART/combined** → UART | The V6X has no S.Bus link to the Teensy on this vehicle, and is not used to drive (only for GPS + IMU). The plan's safety layers move into the Teensy: RC override, a command watchdog (0.5 s), the S.Bus failsafe. |
| QGroundControl mission waypoints | **OpenStreetMap** routes, or off-road | OSM knows where roads, tracks and junctions are, and gives waypoints there. Off-road needs only a start and a goal. |

Everything else is the plan's: Nav2 Smac + MPPI on the semantic elevation map.

## The drive: auto_teensy.cpp, the DGX commands the Teensy (2026-12-10)

No remote: the DGX tells the drive Teensy a speed and a steering, and the Teensy holds the speed itself with the
PID of `pid_teensy.cpp` (tested on the vehicle 2026-12-07). `ugv_drive` (drive.yaml `firmware: auto`):

```
Nav2 /cmd_vel (v m/s, w rad/s)
  -> speed  = v x 3.6 km/h (at most max_kmh, 5)          sign: + gear D, - gear R
  -> steer  = -100 x (w / v) x min_turn_radius_m  %       the car's curvature, + = right, full travel = the minimum radius
  -> "C <km/h> <steer %>" 25 times a second   -- USB -->  Teensy: PID  throttle % = KP e + KI sum(e dt) (+ KFF, KD)
  -> "M <km/h>" each measured speed (V6X GNSS 10 Hz,           e = target - measured, then the UGV frame (UART)
     else the UGV's RS485 dashboard ~1 Hz)
console sticks, gear D/R -> "G D|R" + "T <throttle %> <steer %>" (open loop)
console sticks, gear N   -> "G N" + "P <rotation speed %> <rotate %>" (pivot)   e-stop -> "X"   HOLD -> "C 0 0"
```

Firmware: `scripts/low_level_control/RE_UGV_UART/combined/auto_teensy.cpp` (+ `usb_names.c`: USB name UGV-DRIVE);
copy both into `src/` (alone) and `pio run -t upload`. Its own safety, whatever the DGX does: no command for 0.5 s =
stop; port closed = the radio-lost frame; `X` = throttle 0 at once, gear N; at most 8 km/h, 50 % throttle (PID),
30 % (sticks), 80 % steering, 30 % rotation speed (pivot, gear N only, never with throttle); a new direction only from a standstill; no speed reading = no PID throttle. Tests:
`g++ -std=c++17 -Wall -Wextra alt_codes/auto_teensy/test_auto_teensy.cpp -o /tmp/t && /tmp/t` (from RE_UGV_UART).

**Near people: `combined/auto_teensy_safe.cpp`** (flash it in place of `auto_teensy.cpp`: only one of the two in
`src/`). The same commands and status (plus `safe=1`), so nothing else changes. Its limits (settings at its top):

| | auto_teensy | auto_teensy_safe |
|---|---|---|
| speed, autonomy (C) | 8 km/h, both ways | 5 km/h forward, 2 km/h back |
| throttle, sticks (T) | 30 % | 20 % forward, 12 % back, and a governor: over 4 km/h forward (2 back), measured, the throttle is cut |
| throttle rise | 20 %/s | 8 %/s (0 → 20 %: 2.5 s); letting go stops as fast as before |
| autonomy's target speed | at once | rises 1 km/h per s |
| steering | 80 %, 0.5 s to full | 60 %, 1 s to full, narrowing to 30 % at 5 km/h |
| pivot (gear N) | 30 % rotation speed | 15 %, rising 5 %/s; the rotate channel 1 s to full |

The governor and the narrowing need a speed reading (the dashboard over RS485, or the GNSS); without one, only the
throttle ceilings hold. Tests: `alt_codes/auto_teensy_safe/test_auto_teensy_safe.cpp`, the same way.

No throttle calibration is needed (the PID finds the throttle). Two things to measure: `min_turn_radius_m` (drive a
circle at full lock: half its diameter), and the PID gains, on blocks first (`KP`, `KI` at the top of the firmware).
Nav2 plans its turns no tighter than `min_turn_radius_m` / the firmware's steering cap: 2.0 / 0.6 = 3.4 m with
`auto_teensy_safe` (`ugv_navigation/config/nav2.yaml`: MPPI `min_turning_r` and `wz_max`, Smac
`minimum_turning_radius`, the velocity smoother). Planned at 2.0 m, a goal behind became a 2 m loop the steering
could not follow, and the UGV swung round on the spot (2026-12-10).
Nav2 plans as a car (MPPI Ackermann) and never pivots; the pivot is for the console's sticks only.

The sections "Who drives" and "The speed calibration" below are the older path, `firmware: remote`
(`alt_codes/combined_teensy/autonomous_safe.cpp`, the remote as safety pilot).

## Who drives (firmware: remote)

The Teensy decides, every 22 ms, and the remote always wins:

| Mode (console / `/ugv/drive/mode`) | Who drives | Needs |
|---|---|---|
| `REMOTE` (`RC`) | the RC transmitter | — |
| `MANUAL` | the console's remote: on the screen, the keys, a gamepad or the TX16S on USB — the same channels as the radio's (gear R N D, throttle, steering, rotation speed, rotate) | the remote on and **hands-off** |
| `AUTO` | Nav2's `/cmd_vel` (missions) | hands-off, and the **calibration** |
| `HOLD` | the DGX, holding still | hands-off |

**Hands-off** = the remote's radio link up, gear switch at N, all four drive
sticks at rest. Asking for MANUAL / AUTO / HOLD sends `H 1` to the Teensy; it
refuses unless the remote is hands-off, and says why (the console shows it).
Then it arms (gear N, stop, 2 s) and drives.

**Taking over:** touch any stick or the gear switch. The drive goes back to the
remote in the same frame, the speed is cut (the gear changes to the switch's
N), and the DGX can only get it back by an operator asking again. A mission in
progress pauses.

**Stops, fastest first:** a stick on the remote · the console's E-STOP (Space)
· the DGX silent 0.5 s (the Teensy drops it) · the remote switched off or out
of range (radio lost: failsafe frame, disarm) · the console silent 0.5 s in
MANUAL (ugv_drive stops).

### The firmware's limits on the DGX

`scripts/low_level_control/RE_UGV_UART/combined/autonomous_safe.cpp` (with
`combined/usb_names.c`) is the **SAFE** build: what the drive Teensy runs when the
vehicle runs with the DGX and the console. To flash it, move `src/sbus_to_uart_safe.cpp`
out of `src/` and the two `combined/` files in, then `pio run -t upload`; swap back
for the remote-only firmware. `alt_codes/combined_teensy/` keeps both settings and
the PC test. On top of the limits everyone has
(speed 10 %, `L` up to 30 %; rotate travel 30 %; slow ramps), the DGX gets:

| | SAFE | DEFAULT (`alt_codes/combined_teensy/autonomous_default.cpp`) |
|---|---|---|
| speed, % of full | 10, whatever `L` says | 100 |
| steering travel | 50 % | 100 % |
| rotate travel (pivot) | 30 % | 100 % |
| steering, centre to full | ≥ 1 s | ≥ 0.5 s |

To go to DEFAULT, put `autonomous_default.cpp` in `src/` instead of
`autonomous_safe.cpp` and flash. The PC test covers both:
`alt_codes/combined_teensy/test_autonomous.cpp`.

In MANUAL the console is a remote: `/ugv/drive/sticks` carries the channels
`sbus_to_uart` reads from the radio, in stick % — gear switch R N D, throttle
0..100 (D and R), steering, rotation speed 0..100 (N), rotate — and the drive
node passes them to the Teensy as they are, so its limits, ramps and gear cut
treat them exactly as the remote's. The Teensy's status line also carries the
remote's own sticks (`rgear rthr rsteer rspd rrot`), whoever drives: with the
console's **Remote** button (its 2.4 GHz radio) the remote drives and the console shows its
sticks live.

## The speed calibration ("I have not reverse-engineered speed") (firmware: remote)

You do not need to. The UART frame carries stick positions, not speeds, so
there is no speed field to find. What autonomy needs is what each stick
position **does on the ground**, and that is measured, not decoded:

```bash
./scripts/run/operate/drive.sh --calibrate
```

It takes the drive (remote hands-off), drives a few output levels forward and
back, pivots left and right, and curves left and right, measuring with the
**CUAV V6X**; then it writes `ugv/src/high_level/control/ugv_drive/config/calibration.yaml`:

```yaml
forward:   [[0, 0.0], [3, 0.0], [5, 0.18], [10, 0.55]]   # output % -> m/s (a dead band is a flat start)
pivot:     [[0, 0.0], [5, 0.12], [10, 0.41]]             # rotation-speed output % -> rad/s
curvature: [[0, 0.0], [25, 0.08], [50, 0.21]]            # steering output % -> 1/m
```

**Where the measured speed comes from (for now).** `ugv_fcu` publishes
`/ugv/fcu/velocity`: PX4's EKF2 velocity — the V6X's IMU held to the NEO 3 Pro's
GNSS Doppler velocity — turned into the vehicle's forward speed (signed: reverse
is negative), plus the gyro's yaw rate. The IMU alone is not used for speed: it
drifts within seconds. Without a GNSS fix there is no speed (NaN), so calibrate
under open sky. `drive.sh --calibrate --lio` measures with FAST-LIO2 instead.
The UGV's own speed will come from its RS485 bus once decoded; a node publishing
the same message type (`geometry_msgs/TwistWithCovarianceStamped`) replaces the
V6X by changing `speed_topic` in `drive.yaml` — nothing else.

Space: ~8 m clear ahead and behind, 4 m to each side. Re-run it on a new
surface (grass and tarmac differ). Until it exists, AUTO is refused; MANUAL
works without it. `closed_loop: true` in `drive.yaml` adds a PI on the measured
speed on top, for slopes and mud.

How `/cmd_vel` becomes sticks (`ugv_drive/mixer.py`): forward / back is gear D /
R with the throttle from `forward` / `reverse` and the steering from the
curvature `w / v`; slow with a turn is a **pivot** (gear N, rotation speed,
direction). Gear changes only ever happen with the speed sticks at zero and the
Teensy reporting zero output: speed down, wait, shift, wait, speed up.

## Missions

From the console: **EDIT POINTS ON MAP**, click the points, **PLAN ROUTE**, look
at it, **START**. The vehicle drives it on its own; a dropped link does not stop
it (the remote and the E-STOP still do).

**The heading calibration comes first** (2026-12-17). After each start of the
stack, the operator turns an arrow on the console's map to where the vehicle
really points and presses Calibrate (`ugv/tools/gcs/README.md`, "Heading
calibration"; or `scripts/run/inspect/mag_cal.sh <deg>`). That true heading goes
on `/ugv/fcu/mag_cal_yaw`; `ugv_fcu` calibrates the V6X's compass to it (PX4's
fixed-heading calibration, `ugv_fcu/compass.py`) and says how it went on
`/ugv/fcu/mag_cal`; the mission node checks that the compass heading then reads
it (`ugv_mission/heading_cal.py`: within `heading_cal_tol_deg` 10 for
`heading_cal_hold_s` 1.5 s, within `heading_cal_timeout_s` 30 s). Until it has,
`start`, `resume` and `rth` are refused ("refused: calibrate the heading first").
`require_heading_cal: false` turns that off; with `heading_source: track` it is
not needed. It lasts until the stack restarts, or `heading_cal_valid_s`. The
status' `heading_cal`: `{state: none | checking | ok | failed | expired,
required, yaw, heading, err, age_s, tol_deg, why, fcu}`.

**There is no mode to choose.** The route is a chain of segments, decided per
stretch: every stretch OpenStreetMap can route is a **road** segment (drawn
solid blue); every stretch it cannot — a point more than 15 m off the road
network, no road between two points, no road data at all — is an **off-road**
segment (dashed amber), driven by the vehicle's own planner below. A mission can
start in a field, join a track, and leave it again for a point in the forest.
A road blocked by something the LiDAR sees (a fallen tree) gets an A* detour
round it, and the route carries on.

### Road segments (OpenStreetMap)

They follow OSM roads, tracks and paths (`ugv_mission/osm.py`), costed for a
tracked vehicle: tracks and small roads preferred, trunk roads avoided,
motorways, steps and private ways never. Waypoints go on **every junction and
every turn**, plus one every *N* metres (the console's "waypoint every").

A stop joins the road at the **closest point on it**, anywhere along a road,
not at the nearest OSM node: a straight road can have its nodes 90 m apart, and
a vehicle standing in the middle of one was sent 35 m back to a node "to join
the road", then forward again past where it stood (2026-12-10). Within 15 m of
a road a stop **merges** into it: from the vehicle to the road 2.5 x its
distance further along (at least 8 m), never across to the line first. An OSM
line is a hand-drawn centre and the GPS is a metre or two off: routed to the
foot of the perpendicular, the route began with a 4.4 m sideways jog, the
vehicle turned on the spot to face it and so off the road it was on. Further
than 15 m, an off-road segment goes straight to the road. The end is the same:
the route leaves the road ahead of the goal.

Roads are cached in `outputs/osm` (on the DGX's disk; `mission.sh --fetch-osm`
writes there too). Inside the container they were lost at every restart, and
never where `--fetch-osm` had saved them (2026-12-12).

Roads come from the Overpass API and are cached; **save them before going
somewhere without signal**:

```bash
./scripts/run/operate/mission.sh --fetch-osm -6.935 107.650 5     # 5 km round a point
```

or **SAVE ROADS** in the console (round the vehicle). With no road data for the
area, the whole route is off-road, and the plan says so.

### Off-road segments (a start and a goal, nothing in between)

The vehicle only ever sees 10 m round itself. The algorithm
(`ugv_mission/grid_planner.py`, `subgoal.py`) is the classic one for unknown
terrain:

1. **Terrain memory.** Everything the terrain map shows is kept for the whole
   mission at 1 m: what was lethal stays lethal.
2. **Optimistic A\*.** From the vehicle to the goal over that memory, ground
   never seen counted as passable at a small extra cost. With nothing seen it
   is a straight line.
3. **Replan** when the memory shows the path blocked (a new obstacle on it), and
   every 10 s.
4. **Route following** (`drive_by: follow`, 2026-12-10). The route itself, from
   the vehicle to 25 m on, goes to Nav2's controller (`follow_path`: MPPI) as the
   path to drive, sent again every second as the vehicle moves along it. MPPI
   goes round what is on it inside its local costmap. No planner in between:
   Smac planned a new path to a new pose 6-8 m ahead every second over a costmap
   that flickers, and the vehicle weaved and stopped. The old way (a sub-goal on
   a ring 6 / 8.5 m out, to NavigateToPose) is `drive_by: subgoal`.
   **Facing the route first.** The controller drives like a car (3.4 m turns);
   the vehicle is tracked and can turn on the spot. When the route leaves more
   than 35 deg from the heading, at a standstill, with nothing lethal in the
   1.75 m circle the hull sweeps, the mission pivots it (`/ugv/drive/pivot`:
   gear N and the firmware's P, as the sticks do; at most `pivot_max_pct`) until
   it faces the route within 12 deg, then follows. It checks the turn's direction
   in the first 2.5 s and reverses it if the error grew. 2026-12-10: facing
   214 deg with the route leaving at 104-130 deg, the controller crept at 0.1 m/s
   and gave up every 10 s.
   **The heading comes from the track, not the compass** (`heading_source:
   track`, 2026-12-10). The V6X's compass, loose on the steel hull, read about
   100 deg off, and the route then lay to the side of a vehicle that faced
   straight down it. The mission lays the vehicle's GPS fixes against its LiDAR
   odometry over the last 60 m driven (`TrackAligner`): the rotation between the
   two tracks is the heading, ~8 deg after 10 m straight, ~3 deg after 50 m.
   Driving by hand teaches it too. With no heading yet, Start first drives
   straight ahead, the way the vehicle points, until it has one (at most 25 m);
   turning on the spot waits for it.
5. **GPS wander.** The route is in `map` (GPS); the vehicle is followed in
   `odom` (LiDAR odometry) through `map -> odom` averaged over a minute
   (`anchor_tau_s`): standing still the GPS moved 1.7 m in 15 s, and the route
   slid under the vehicle with it.
6. **The road, not the verge** (as ROAM does it: Miki et al., *Bridging
   vision-language reasoning and learned control for legged navigation in the
   wild*): while the strip ahead of the hull is the VLM's preferred surface,
   the seen ground that is not costs 0.5 (`terrain.yaml unpreferred_cost`), so
   a route a metre off the road does not pull the vehicle onto the grass. Off
   the road nothing is added; never lethal.
7. **Stuck** (no 1.5 m of progress in 40 s, or Nav2 giving up): the place goes
   into the memory as **blocked**, and A* plans round it. It never tries the
   same dead end twice. On a road whose next 15 m the map shows clear, no
   progress is not a blockage: no mark, no detour (detours round nothing made
   loops), the route is sent again and the console is told to check the drive.
   Turning on the spot compares the heading with the **direction the route
   runs**, not the bearing to the point ahead: a few metres off the OSM line is
   the controller's to close, not a reason to turn.

### Return home

**RETURN HOME** drives back **along the breadcrumb trail** (a point every 2 m
of good GPS), the safest ground there is, cut at the point nearest the vehicle.
Home is the first fix, or **SET HOME**.

## Bring-up, the first time

1. **Firmware, on the bench.** `cd scripts/low_level_control/RE_UGV_UART`;
   run the PC test (first line of `alt_codes/combined_teensy/test_autonomous.cpp`);
   move `combined/*` into `src/` (and `sbus_to_uart_safe.cpp` out); `pio run -t upload`. Then `./scripts/run/operate/drive.sh --check` shows its
   status lines. Check with `uart_sniff.py --decode` on pin 8:
   `H 1` refused with the remote off; accepted hands-off; `D N 0 0 0 0` for 2 s
   arms; a stick drops it.
2. **Tracks off the ground.** `drive.sh`, then the console: TELEOPERATION, gear D, a little throttle.
   Touch a stick: back to the remote. Stop the console: tracks stop.
3. **Calibrate**, on the ground, open space: `drive.sh --calibrate`.
4. **AUTO without a mission**: `autonomy.sh`, AUTO in the console, a goal from
   rviz 10 m away.
5. **A short road mission**, then a short off-road one, remote in hand.

```bash
./scripts/run/operate/gcs.sh                 # everything (autonomy.sh) and the console, on the DGX
./scripts/run/operate/gcs.sh --teleop        # step 2: drive, missions, camera and rosbridge only
./scripts/run/operate/gcs.sh --host <dgx>    # the console alone, on another machine (the DGX runs autonomy.sh)
```

## Topics

| Topic | Type | From → to |
|---|---|---|
| `/ugv/drive/mode` | `std_msgs/String` | console, mission → drive: `RC` `MANUAL` `AUTO` `HOLD` |
| `/ugv/drive/sticks` | `std_msgs/String` (JSON) | console → drive: `{gear, thr, steer, speed, rotate}`, stick % as the radio's, 10 Hz |
| `/ugv/drive/state` | `std_msgs/String` (JSON) | drive → console, mission: mode, Teensy status, events |
| `/ugv/estop` | `std_msgs/Bool` | console, anyone → drive |
| `/ugv/mission/command` | `std_msgs/String` (JSON) | console → mission: plan, start, pause, resume, abort, rth, set_home, fetch_osm; `override` (the operator took the sticks: paused without asking for HOLD) |
| `/ugv/mission/status` | `std_msgs/String` (JSON) | mission → console, 2 Hz |
| `/ugv/mission/geometry` | `std_msgs/String` (JSON) | mission → console: waypoints, route, path, trail, home |
| `/ugv/fcu/mag_cal_yaw` | `std_msgs/Float64` | console (Calibrate), `mag_cal.sh` → `ugv_fcu` (PX4's fixed-heading compass calibration) and the mission's check: the vehicle's true heading, deg from north |
| `/ugv/fcu/mag_cal` | `std_msgs/String` (JSON) | `ugv_fcu` → mission, console: how the calibration went, `{state: sent / accepted / done / refused / failed, text, yaw, t}`, the last one latched |
| `/ugv/cam/zoom/ptz/command` | `std_msgs/String` (JSON) | console → the zoom camera's lens (`ipcam_node.py`): `{zoom}` / `{focus}` -1..1 every 0.2 s while held, 0 to stop; `{wide: true}`; `{stop: true}`. Silent for 1 s: stopped |
| `/ugv/cam/zoom/ptz/state` | `std_msgs/String` (JSON) | `ipcam_node.py` → console, 4 Hz while subscribed: `state`, `ok`, `error`, `moving`, `wide`, `focusing` |
| `/ugv/drive/driver` | `std_msgs/String` (JSON) | console → drive (and the other consoles): `{op: claim / beat / release, id, name}`: D (driver) / S (subscriber). The drive node keeps one driver (`ugv_drive/driver_lock.py`): a claim is granted only while nobody else is, a beat every second keeps it, a release or 5 s of silence ends it (in MANUAL the vehicle then holds). Its state says who: `driver: {id, name, age_s, since_s}` or null, `driver_lock`. Sticks only from the driver (`src`), MANUAL only with one; mission commands carry `src` and are taken only from the driver (2026-12-17; before: `/ugv/drive/owner`, 2026-12-16) |
| `/ugv/horn` | `std_msgs/Bool` | console → the horn (nothing sounds it yet): `true` every 0.2 s while both horn circles (or `H`) are held, `false` at the release. Whatever drives the horn should stop 0.5 s after the last `true` |
| `/ugv/override/event` | `std_msgs/String` (JSON) | console → `override_recorder_node.py`: `{event: start / reason / end, id, trigger, reason, note, outcome, ...}` when the operator takes the sticks from AUTO |
| `/ugv/override/saved` | `std_msgs/String` (JSON) | `override_recorder_node.py` → console: the folder an override was kept in, and its summary |

## Tests

```bash
python3 -m pytest ugv/src/high_level/control/ugv_drive/test ugv/src/high_level/navigation/ugv_mission/test -q
g++ -std=c++17 -Wall -Wextra alt_codes/combined_teensy/test_autonomous.cpp -o /tmp/t && /tmp/t   # in RE_UGV_UART
```

| Suite | What it pins down |
|---|---|
| `test_autonomous` | the guards (as sbus_to_uart_safe's); `H 1` refused unless hands-off; a stick takes over in one frame and the DGX cannot take it back; silence and radio loss end the DGX's drive; the DGX's caps hold after `L 30`; a 300 000-frame fuzz |
| `test_drive` | the status line (and the remote's own sticks); the console's sticks as the radio's; the calibration's inverse (dead band, saturation); pivot hysteresis; never a gear change with a speed stick up |
| `test_override_log` | an override's record: the 5 s before (one picture a second, the newest last), the reason and note (the latest wins), the distance driven (odometry, else GPS), the LOG.md row and index.jsonl |
| `test_driver_lock` | D / S: the first claim wins, the second is refused; beats keep it; a release or 5 s of silence frees it; a driver back before anyone else keeps it |
| `test_heading_cal` | the heading calibration: refused until the compass holds the heading set; across north; a swing restarts the hold; the V6X's refusal fails it at once; no heading or no change fails it after 30 s; `valid_s` |
| `test_logging` | no line of any node logs at two severities: rclpy kills the node for it (2026-12-22: `mission_node`, and with it the console's GPS) |
| `test_mission` | geodesy and the GPS→map frame; OSM: junction / turn / spacing waypoints, off-road legs, the offline cache; A* round a wall and replanning when it grows; the sub-goal finds the gap and the dry way round |
