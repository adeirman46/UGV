# micro-ROS and ROS 2

The STM32 is a ROS 2 node. It publishes `sensor_msgs/Imu`, `sensor_msgs/NavSatFix`
and `nav_msgs/Odometry` itself, subscribes to `/cmd_vel` and `/ugv/estop`, and
offers a service — over **one USB cable** to the laptop, Jetson or DGX.

```
   ┌─────────────┐   USB (ST-LINK)   ┌──────────┐          ┌───────────┐
   │ STM32G474RE │◄─────────────────►│  agent   │◄────────►│ ROS 2     │
   │  micro-ROS  │  SWD flashing +   │ uros.sh  │  topics  │ graph     │
   │             │  USART2 XRCE-DDS  └──────────┘          └───────────┘
   └─────────────┘
```

The same cable does the flashing and the data. There is no second adapter, no
second wire, and no protocol to learn: everything above the agent is ordinary
ROS 2.

**The one thing to understand:** micro-ROS needs an **agent** running on the
host. The board speaks XRCE-DDS, which is binary; the agent turns it into DDS
that the rest of the graph understands. No agent, no topics — and that is the
first thing to check when nothing appears.

## Run it

```bash
./scripts/ugv.sh flash sensor_hub
./scripts/run/module/uros.sh                     # the agent
ros2 topic list
```

## Wiring

The USB cable you already use to flash it. USART2 (PA2/PA3) is wired on the
Nucleo to the ST-LINK's virtual COM port, and the ST-LINK carries both that and
the SWD debug channel over the one connector.

Nothing to wire, nothing to buy.

## The topics

| Topic | Type | Rate | QoS |
|---|---|---|---|
| `/ugv/imu/data` | `sensor_msgs/Imu` | 25 Hz | best-effort |
| `/ugv/gnss/fix` | `sensor_msgs/NavSatFix` | 1 Hz | best-effort |
| `/ugv/odom/fused` | `nav_msgs/Odometry` | 25 Hz | best-effort |
| `/ugv/events` | `std_msgs/String` | as they happen | reliable |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | 1 Hz | reliable |
| `/cmd_vel` | `geometry_msgs/Twist` | **in** | reliable |
| `/ugv/estop` | `std_msgs/Bool` | **in** | reliable |
| `/ugv/reset_odometry` | `std_srvs/Trigger` | service | — |

All standard types. Nothing above the agent needs a custom message package, and
`ros2 topic echo`, rviz, rqt, foxglove and `ros2 bag` all work unmodified.

### QoS is not a detail

**Best-effort** for sensors. Sensor data is a sampled signal: if a sample cannot
get through, drop it and send the next one. Retransmitting a stale reading over a
serial link with no bandwidth to spare delays the fresh one behind it.

**Reliable** for commands and the e-stop. A dropped velocity command is a vehicle
that keeps its last one; a dropped e-stop is worse. These are events, not
samples, and that difference decides the QoS.

### The command path

`/cmd_vel` goes through `CommandHandler` — speed and yaw-rate limits, the e-stop
latch, and a 300 ms brake-on-silence. There is one entry point and one place to
review it.

Two command paths with different safety behaviour would be two vehicles, and the
one nobody tested is the one that runs someone over.

## The agent will not always be there

A vehicle powers up before its computer does. A computer reboots while the
vehicle is running. Neither is a fault, so the link is a state machine:

```
kWaitingAgent ─ping 500 ms─► kAvailable ─create─► kConnected
      ▲                                                │
      └──────── kDisconnected ◄── agent stops answering ┘
                (destroy everything first)
```

**Destroying on disconnect is not optional.** micro-ROS entities hold slots in a
pool sized at compile time. Leaking them across a reconnect means the third or
fourth agent restart silently fails to create a publisher, and the vehicle comes
back with only *some* of its topics.

The state is visible from the agent's own output, and the board's health lands
on `/diagnostics` once it connects.

## Adding a message type

micro-ROS has **no runtime type discovery**. Every type is compiled into the
firmware, so adding one is a rebuild, not a configuration change.

**A standard type** (anything in `sensor_msgs`, `geometry_msgs`, `std_msgs`,
`nav_msgs`) is already available:

1. add the publisher in `create_entities()` in
   [`uros_link.cpp`](../ugv/src/low_level/modules/ugv_uros/src/uros_link.cpp)
2. add the field to `Sample`
3. raise `RMW_UXRCE_MAX_PUBLISHERS` if you pass ten
4. `./scripts/ugv.sh flash sensor_hub`

**A custom `ugv_msgs` type** additionally needs the package built into the
firmware image. micro_ros_platformio looks in `extra_packages/`:

```bash
mkdir -p ugv/src/low_level/projects/sensor_hub/extra_packages
ln -s ../../../../high_level/ugv_msgs \
      ugv/src/low_level/projects/sensor_hub/extra_packages/ugv_msgs
rm -rf ugv/src/low_level/projects/sensor_hub/.pio/libdeps   # force a rebuild
```

The micro-ROS library is rebuilt from scratch when `extra_packages` changes,
which takes a few minutes — it is running colcon inside the PlatformIO build.

> Keep custom types for things that genuinely have no standard equivalent.
> `McuStatus` earns one; a pose does not. A standard type is readable by rviz,
> foxglove, every tutorial and every future maintainer, and a custom one is
> readable by this repository.

## Cost

`sensor_hub` uses **26.9% of flash (141 KB)** and **25% of RAM (33 KB)** on a
512 KB / 128 KB part. micro-ROS is most of that. Comfortable.

## When it does not work

| Symptom | Cause |
|---|---|
| Agent prints nothing, no topics | Wrong port, or a bring-up firmware (`imu`, `gnss_rtk`) is flashed instead of `sensor_hub`. |
| Topics listed but `echo` shows nothing | **QoS mismatch.** The sensor topics are best-effort; a reliable subscriber never connects to them, and ROS 2 reports no error. `ros2 topic echo --qos-reliability best_effort`. |
| Topics appear then vanish | The agent was restarted. A reconnect takes about a second; the board rediscovers it on its own. |
| Some topics missing after several restarts | Entities leaked across a reconnect — the pool is full. Reset the board. |
| Nothing at all | Start at the bottom: `./scripts/run/inspect/diagnose.sh`. |
