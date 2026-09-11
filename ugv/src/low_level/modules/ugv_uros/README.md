# ugv_uros

micro-ROS on the vehicle, **next to** the ASCII protocol rather than instead of
it.

```
USART2  PA2/PA3    -> ST-LINK VCP  /dev/ttyACM0   $UGV... ASCII
UART4   PC10/PC11  -> USB-serial   /dev/ttyUSB0   micro-ROS XRCE-DDS
```

One firmware, both links, at the same time, on different wires.

```bash
./scripts/ugv.sh flash sensor_hub_uros     # micro-ROS build
./scripts/run/module/uros.sh                      # start the agent
```

## Why both

micro-ROS **is** the integration: real ROS 2 topics, services and actions, with
real message types, so a node subscribes to `/ugv/imu/data` and neither end knows
a microcontroller is involved.

The ASCII line is what you debug the integration **with**. micro-ROS needs an
*agent* on the host; with no agent the board publishes nothing and offers no way
to ask why. `cat /dev/ttyACM0` needs no agent, no discovery and no ROS at all —
which is why [`dashboard.sh`](../../../../../scripts/run/inspect/dashboard.sh),
`imu.sh --no-gui` and `gps.sh --raw` keep working on a machine where ROS is broken,
absent, or simply not started yet.

> **They are on separate wires on purpose.** XRCE-DDS is binary and framed;
> `$UGV` lines are text. Sharing one UART gives each parser the other's bytes to
> treat as corruption — and the ASCII link is precisely what you reach for when
> micro-ROS is the thing that is broken.

## The same topics as the ASCII bridge

| Topic | Type | Direction |
|---|---|---|
| `/ugv/imu/data` | `sensor_msgs/Imu` | out, best-effort |
| `/ugv/gnss/fix` | `sensor_msgs/NavSatFix` | out, best-effort |
| `/ugv/odom/fused` | `nav_msgs/Odometry` | out, best-effort |
| `/cmd_vel` | `geometry_msgs/Twist` | **in**, reliable |
| `/ugv/estop` | `std_msgs/Bool` | **in**, reliable |
| `/ugv/reset_odometry` | `std_srvs/Trigger` | service |

Identical to what the micro-ROS agent publishes from the ASCII stream, deliberately:
a consumer cannot tell which link is driving the vehicle, so swapping one for the
other changes nothing above.

> **Do not run both bridges at once.** Two publishers on one topic is two
> vehicles' worth of data interleaved. Run the micro-ROS agent *or* the micro-ROS
> agent — the firmware can serve both wires, but only one should be bridged into
> the ROS graph at a time.

### QoS is not a detail

**Best-effort** for the sensor streams. Sensor data is a sampled signal: if a
sample cannot get through, the right thing is to drop it and send the next one,
not to retransmit a stale reading over a serial link with no bandwidth to spare.

**Reliable** for commands and the e-stop. A dropped velocity command is a vehicle
that keeps its last one; a dropped e-stop is worse. These are events, not
samples, and that difference decides the QoS.

## Commands take the same safety path

A `/cmd_vel` from ROS 2 goes through `CommandHandler::accept_velocity()` — the
same speed and yaw-rate limits, the same e-stop latch, and the same 300 ms
timeout as a command from the ASCII link.

Two command paths with different safety behaviour would be two vehicles, and the
one nobody tested is the one that runs someone over.

## The agent will not always be there

A vehicle powers up before its computer does; a computer reboots while the
vehicle is running. Neither is a fault, so this is a state machine:

```
kWaitingAgent  ─ping every 500 ms─►  kAvailable  ─create─►  kConnected
      ▲                                                          │
      └───────────  kDisconnected  ◄──── agent stops answering ───┘
                    (destroy everything first)
```

**Destroying on disconnect is not optional.** micro-ROS entities hold slots in a
pool sized at compile time. Leaking them across a reconnect means the third or
fourth agent restart silently fails to create a publisher, and the vehicle comes
back with only *some* of its topics.

The state is reported in `$UGVSTA` on the ASCII line, so the link that needs no
agent is the one that tells you why the agent-based link is quiet.

## Cost

| | flash | RAM |
|---|---|---|
| `sensor_hub` | 12.2% (64 KB) | 6.2% (8 KB) |
| `sensor_hub_uros` | 26.6% (140 KB) | 26.3% (34 KB) |

About 75 KB of flash and 26 KB of RAM. Comfortable on a 512 KB / 128 KB part,
and not free — which is why it is an environment and not the default.

## Adding a topic

micro-ROS has **no runtime type discovery**: every message type is compiled in.
A new standard-type topic is a publisher in `create_entities()` and a field in
`Sample`. Custom `ugv_msgs` types need the package built into the firmware —
see [docs/microros.md](../../../../../docs/microros.md).

## `-Werror` belongs to our code

`common.ini` sets `-Wall -Wextra -Werror`, and PlatformIO hands those to the
*library* build too — including ~200 vendored C files of rcutils, rcl and rclc
that were never written under them. The build dies on `unused parameter
'buffer'` inside rcutils: dozens of errors, none ours, none fixable here.

So `env:sensor_hub_uros` unsets them globally and restores them for `src/` only
via `src_build_flags`. Our firmware stays as strict as every other project.
