# The link

The vehicle is on Starlink. The operator is on a tablet on 4G. Neither has a
public address — Starlink puts every dish behind carrier-grade NAT, and a phone
on a mobile network is behind another — so neither can accept an inbound
connection from the other.

Two pieces, and only two.

| | |
|---|---|
| **Tailscale** | gets through the CGNAT and gives each machine a stable `100.x` address |
| **rosbridge** | carries the topics to the tablet over a WebSocket |

```
  VEHICLE (Jetson, on Starlink)               OPERATOR (tablet, on 4G)
  ┌──────────────────────────────┐           ┌──────────────────────────────┐
  │  camera · LiDAR · MCU        │           │  the console                 │
  │      ↓ local DDS (lo)        │           │      ↑ WebSocket             │
  │  ┌────────────────────────┐  │           │  ┌────────────────────────┐  │
  │  │ rosbridge_server :9090 │  │           │  │ roslibjs               │  │
  │  └───────────┬────────────┘  │           │  └───────────┬────────────┘  │
  └──────────────┼───────────────┘           └──────────────┼───────────────┘
                 └────────── Tailscale (WireGuard) ─────────┘
                          dish ↔ cell tower, CGNAT both ends
```

Tailscale runs **in a container**, so nothing is installed on the host. Because
that container shares the host's network namespace, the `tailscale0` it brings
up *is* the host's — every other container, and the host itself, reach the mesh
through it. Moving to the Jetson is `docker compose up -d tailscale`.

```bash
./scripts/setup/machine/starlink.sh            # join the mesh; prints a login URL
./scripts/setup/machine/starlink.sh --status   # who is on it, and this machine's 100.x
./scripts/run/operate/tablet_teleop.sh --camera 2     # rosbridge + the console
```

Log in with the **same account** on the vehicle and on the tablet. That is what
puts them in one mesh; there is nothing else to configure.

## Why there is no DDS bridge

The original architecture called for `zenoh-bridge-ros2dds`. It is not here, for
two independent reasons — and the second one is why it has been dropped rather
than deferred.

**It cannot be installed.** Every binary Eclipse publish needs glibc 2.38:

```
.deb             Depends: libc6 (>= 2.38) — this is Ubuntu 22.04, with 2.35
gnu standalone   /lib/x86_64-linux-gnu/libc.so.6: version `GLIBC_2.38' not found
musl standalone  needs /lib/ld-musl-x86_64.so.1 and musl's libgcc_s.so.1
```

ROS 2 Humble is tied to 22.04, so the base cannot simply move forward.

**It would not have helped.** A tablet has no DDS stack at all. ROS Mobile,
Foxglove and the console here all speak WebSocket, so a DDS bridge would still
need rosbridge on top of it. For the client that actually needs the link, Zenoh
was never the path.

It becomes relevant only when a second ROS 2 **machine** — the DGX, at base —
joins the same graph. The answer then is ROS 2 Jazzy on Ubuntu 24.04, which has
glibc 2.39, or building Zenoh from source with a Rust toolchain. Not another
release archive.

## What crosses, and what must not

`image_raw` is 640×480×3 at 30 fps — **220 Mbit/s**. A Starlink uplink is
1.5–2.5 Mbit/s. Sending everything does not degrade gracefully: it saturates the
uplink, and then `/ugv/estop` does not get through either.

So the camera publishes a compressed copy and that is what crosses. Measured
across the mesh, from a client behaving exactly as the tablet does:

```
135 frames / 12.0 s = 11.2 fps, mean 21 KiB  →  1.89 Mbit/s
```

That includes rosbridge's base64 — its protocol is JSON, so a binary payload
costs a third more on the wire than on disk. It still fits.

| Crosses | Does not |
|---|---|
| `…/image_raw/compressed` | `…/image_raw` — 100× larger |
| `/gps/filtered`, `/odometry/filtered` | `/livox/lidar` — the point cloud |
| `/ugv/imu/data`, `/diagnostics` | `/tf` at full rate |
| `/cmd_vel`, `/ugv/estop` | anything at sensor rate |

The point cloud never crosses. It is consumed on the vehicle by FAST-LIO2, and
the operator sees the *result* — a pose and a plan — not the raw scan.

## Two failures worth knowing about

**TCP head-of-line blocking.** A WebSocket runs over TCP, so a burst of video
can delay the joystick message queued behind it. Bandwidth is not the only
reason to keep video and control separate. Done for the phone (2026-12-10): the IP
cameras go to the APK as their own H.264 over WebRTC (MediaMTX, `scripts/run/module/video_relay.sh`:
HTTP 8889 for the WHEP sign-in, 8189 UDP / TCP for the media), control stays on
rosbridge. The JPEG path remains for the desktop console and as the phone's fallback,
and slows down with the round trip.

**Silence stops the vehicle.** `ugv_gcs_bridge` sends gear N and throttle 0
after 0.5 s with no command, and a satellite handover drops the link for a few
hundred milliseconds — so the vehicle stops in ordinary operation and resumes
on the next command. The e-stop (`/ugv/estop`) is different: it latches, and only
an explicit `false` clears it.

## DDS stays on loopback

`ROS_DOMAIN_ID` is 0 and DDS does not leave the machine. Two reasons, both
learned the hard way: discovery multicast was being sprayed onto the LiDAR's
dedicated link, and two machines on one LAN each half-discovered the other and
then said nothing.

`UGV_DDS_LAN=1` is the switch for deliberate multi-machine DDS on a trusted LAN.
Across the internet, rosbridge is the path.

> `ROS_LOCALHOST_ONLY=1` is actively **unset**, not merely left alone: the DDS
> profile decides where discovery goes, and the variable on top of it confines
> some processes and not others, while everything reports success. Without
> multicast on loopback, `docker/dds/fastdds_localhost.xml` lists 64 unicast
> discovery ports, so the twentieth process still finds the first.
