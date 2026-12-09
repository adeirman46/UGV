# Autonomous missions: from a point on the map to the tracks

How the vehicle drives itself to GPS points, on roads and off them, and how an
operator stays in charge. The perception and map stages (A–D) are in
[autonomy.md](autonomy.md); this page is what sits on top of them.

```
 operator console (ugv/tools/gcs, ./scripts/run/operate/gcs.sh)
        │  ws://<dgx>:9090  rosbridge
        ▼
 ugv_mission ── route: OSM roads, or off-road A* ── sub-goal every 0.5 s ──► Nav2 (Smac + MPPI)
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

## Who drives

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
console's link on **2.4 GHz** the remote drives and the console shows its
sticks live.

## The speed calibration ("I have not reverse-engineered speed")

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
4. **Sub-goal.** Every tick the path's point 8 m ahead is the target; on the
   live costmap a ring of candidates 6 and 8.5 m out is scored on terrain cost
   along the way (three lines, the vehicle's width; lethal anywhere = out),
   turning, progress and memory, and the best goes to Nav2. So it takes the
   gap in a log, and the dry way round water the VLM marked.
5. **Stuck** (no 1.5 m of progress in 40 s, Nav2 giving up, or no way forward
   in view): the place goes into the memory as **blocked**, and A* plans round
   it. It never tries the same dead end twice.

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
| `/ugv/mission/command` | `std_msgs/String` (JSON) | console → mission: plan, start, pause, resume, abort, rth, set_home, fetch_osm |
| `/ugv/mission/status` | `std_msgs/String` (JSON) | mission → console, 2 Hz |
| `/ugv/mission/geometry` | `std_msgs/String` (JSON) | mission → console: waypoints, route, path, trail, home |
| `/ugv/cam/zoom/ptz/command` | `std_msgs/String` (JSON) | console → the zoom camera's lens (`ipcam_node.py`): `{zoom}` / `{focus}` -1..1 every 0.2 s while held, 0 to stop; `{wide: true}`; `{stop: true}`. Silent for 1 s: stopped |
| `/ugv/cam/zoom/ptz/state` | `std_msgs/String` (JSON) | `ipcam_node.py` → console, 4 Hz while subscribed: `state`, `ok`, `error`, `moving`, `wide`, `focusing` |

## Tests

```bash
python3 -m pytest ugv/src/high_level/control/ugv_drive/test ugv/src/high_level/navigation/ugv_mission/test -q
g++ -std=c++17 -Wall -Wextra alt_codes/combined_teensy/test_autonomous.cpp -o /tmp/t && /tmp/t   # in RE_UGV_UART
```

| Suite | What it pins down |
|---|---|
| `test_autonomous` | the guards (as sbus_to_uart_safe's); `H 1` refused unless hands-off; a stick takes over in one frame and the DGX cannot take it back; silence and radio loss end the DGX's drive; the DGX's caps hold after `L 30`; a 300 000-frame fuzz |
| `test_drive` | the status line (and the remote's own sticks); the console's sticks as the radio's; the calibration's inverse (dead band, saturation); pivot hysteresis; never a gear change with a speed stick up |
| `test_mission` | geodesy and the GPS→map frame; OSM: junction / turn / spacing waypoints, off-road legs, the offline cache; A* round a wall and replanning when it grows; the sub-goal finds the gap and the dry way round |
