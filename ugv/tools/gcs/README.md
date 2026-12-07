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

**The link**, `4G | STARLINK | 2.4 GHz`. 4G and Starlink are the vehicle's internet (the DGX's gateway switch,
[`ugv/tools/network/gateway_switcher.py`](../network/gateway_switcher.py), UDP 5005): this console drives over it,
and the green dot marks which one is in use. **2.4 GHz** is the remote's own radio: the remote drives, exactly as
`sbus_to_uart` passes it to the UGV, and the sticks on the screen show its sticks live (blue). The lit button is
what the vehicle is driven over right now. Changing it asks first (slide to confirm).

**Two modes**, next to it; changing mode asks first too:

| | |
|---|---|
| **TELEOPERATION** | the camera full screen and the remote, as `sbus_to_uart` reads it from the radio: the left gimbal rotates (CH4, left / right), the right one is the throttle, up from the middle only (CH2; in N the rotation speed, CH3) and the steering (CH1), and the gear switch D / N / R (SC, CH7) between them. Keys: `W` throttle, `A` `D` steer, `Q` `E` rotate, `1` `2` `3` = D N R; or a gamepad, or the TX16S on USB. A gear change with the throttle up stops the vehicle until the throttle is back at stop, as with the remote. Hold / Remote on the left |
| **AUTONOMOUS** | the map full screen and the **MISSION** panel: click points, *Plan route*, *Start mission*. Each stretch follows OpenStreetMap roads where they exist (blue, a waypoint at every junction and turn), and the vehicle's own off-road planner where they don't (dashed amber). Start / Pause, Home, Stop on the left. The panel hides to the right edge (`›`, or `M`); then the camera buttons show as in teleoperation, and a MISSION tab at the bottom right brings it back |

Top right: GNSS accuracy (CUAV V6X + NEO 3 Pro), speed, link delay, clock, settings, **E-STOP**. The status pill says
who drives and why; click it for the details and to give control back to the remote. The round button at the top of
the right edge switches camera (`C`): front, terrain risk (SAM 3.1), CCTV (MediaMTX WebRTC on port 8889, when the
vehicle runs it); the camera buttons change only which camera is shown. The small window at the bottom swaps
camera and map.

**Safety.** The remote is always the safety pilot. The vehicle hands the drive to this console (or to autonomy) only
while the remote is on, its gear switch at N and its sticks at rest, and takes it back the moment one moves.
`Space` is E-STOP anywhere in the window; releasing it is slide-to-confirm and leaves the remote in control.
Teleoperation commands (`/ugv/drive/sticks`) go out at 10 Hz, zeros included: if they stop, the vehicle stops.
The topics: [docs/missions.md](../../../docs/missions.md#topics).

## Files

| | |
|---|---|
| [`ugv_gcs.py`](ugv_gcs.py) | the Qt window: loads `web/`, and adds what a page cannot do (the gateway switch, the gamepad / TX16S on `/dev/input/js*`, the command line) |
| [`gamepad.py`](gamepad.py) | the Linux joystick API, read without extra packages |
| [`web/`](web/) | the console itself: `index.html`, `app.js`, `app.css`, Leaflet vendored in `web/leaflet/` |
| [`requirements.txt`](requirements.txt) | PySide6 with Qt WebEngine (its own wheel on aarch64, the DGX Spark) |

There is no build step: edit `web/`, close the console (`Ctrl+Q`) and run `gcs.sh` again. `F11` toggles full
screen.
