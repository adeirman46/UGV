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

**The link**, `4G | STARLINK | 2.4 GHz`. 4G and Starlink are the vehicle's internet (the gateway switch,
[`ugv/tools/network/gateway_switcher.py`](../network/gateway_switcher.py), UDP 5005): this console drives over it.
The green dot marks the one in use, as the switcher reports it every 3 s, so a failover it makes by itself shows
here too, with a message. A 4G chosen here stays until it is changed here (no automatic return to Starlink).
The status pill's sheet says which one is in use, whether by hand or automatically, and whether the other one has
internet. `--gateway-host` if the switcher runs on another machine than the vehicle's DGX. **2.4 GHz** is the remote's own radio: the remote drives, exactly as
`sbus_to_uart` passes it to the UGV, and the sticks on the screen show its sticks live (blue). The lit button is
what the vehicle is driven over right now. Changing it asks first (slide to confirm).

**Two modes**, next to it; changing mode asks first too:

| | |
|---|---|
| **TELEOPERATION** | the camera full screen and two sticks. Gear D or R: the left stick is the throttle (up from the middle only), the right one the steering. Gear N pivots, the sticks swapped: the left one turns it (left / right), the right one is how fast (up only). The gear switch D / N / R sits between the sticks on a desktop, in the top-right corner on a phone or tablet. Keys: `W` throttle, `A` `D` steer, `Q` `E` pivot, `1` `2` `3` = D N R; or a gamepad, or the TX16S on USB. On a slow link the camera slows down (down to one frame every 2 s, and one step more while a stick is held) so the commands and the vehicle's state go first. Hold / Remote on the left |
| **AUTONOMOUS** | the map full screen and the **MISSION** panel: click points, *Plan route*, *Start mission*. Each stretch follows OpenStreetMap roads where they exist (blue, a waypoint at every junction and turn), and the vehicle's own off-road planner where they don't (dashed amber). Start / Pause, Home, Stop on the left. The panel hides to the right edge (`›`, or `M`); then the camera buttons show as in teleoperation, and a MISSION tab at the bottom right brings it back |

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
`Space` is E-STOP anywhere in the window; releasing it is slide-to-confirm and leaves the remote in control.
Teleoperation commands (`/ugv/drive/sticks`) go out at 10 Hz, zeros included: if they stop, the vehicle stops.
The topics: [docs/missions.md](../../../docs/missions.md#topics).

**On a phone, from anywhere.** As an app: `dist/pindad_ugv_gcs.apk` (installing it: the top-level README, "The
console on a phone (APK)"; rebuilding it: `python3 ugv/tools/android/build_gcs_apk.py`). Or the same page in the
phone's browser over Tailscale (the phone signed in to the same Tailscale account): `./scripts/run/operate/gcs_phone.sh`
on the DGX serves it on the DGX's Tailscale address only, and prints the address to open,
`http://100.x:8090/?host=100.x`; the page talks to rosbridge on that same address. Held sideways it is the console
without what a phone has no room for (the stick readouts; the 4G / Starlink / 2.4 GHz buttons become icons, and
switch over HTTP 5006 to the gateway switcher, as there is no UDP in a page); held upright it asks to be turned,
and keeps an E-STOP.

## Files

| | |
|---|---|
| [`ugv_gcs.py`](ugv_gcs.py) | the Qt window: loads `web/`, and adds what a page cannot do (the gateway switch and its state, UDP; the gamepad / TX16S on `/dev/input/js*`; the command line) |
| [`gamepad.py`](gamepad.py) | the Linux joystick API, read without extra packages |
| [`web/`](web/) | the console itself: `index.html`, `app.js`, `app.css`, Leaflet vendored in `web/leaflet/` |
| [`requirements.txt`](requirements.txt) | PySide6 with Qt WebEngine (its own wheel on aarch64, the DGX Spark) |

There is no build step: edit `web/`, close the console (`Ctrl+Q`) and run `gcs.sh` again. `F11` toggles full
screen.
