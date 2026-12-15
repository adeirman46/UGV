# outputs

What a run leaves behind. Data, not source — nothing in here is committed.

```
outputs/map_pcd/     point clouds from FAST-LIO2
outputs/overrides/   every time the operator took the drive from AUTO: LOG.md (one row each, with a Fix column),
                     and a folder each with what the autonomy saw and planned and what the operator drove instead
                     (override_recorder_node.py; ugv/tools/gcs/README.md, "Override")
```

## Recording

```bash
./scripts/run/system/fastlio2.sh --save-map              # -> map_pcd/scans.pcd
```

## Looking

```bash
./scripts/run/inspect/map.sh          # the newest recording
./scripts/run/inspect/map.sh --list   # everything recorded
```

`map_pcd/scans.pcd` is FAST-LIO2's registered cloud: every point the LiDAR
returned, in the odometry frame. It is the evidence, and it can be re-processed
later at any resolution. What the planner reasons about is the semantic
elevation map, which is robot-centric and live (rviz: `/ugv/terrain/grid_map`),
not a file.

## The thing that loses a whole drive

**The PCD is written on a CLEAN shutdown.** Ctrl-C and let it exit; `kill -9`
discards it silently, because the write happens in the shutdown path. To bank a
long survey without stopping:

```bash
./scripts/ugv.sh bash -lc "ros2 service call /map_save std_srvs/srv/Trigger"
```
