# Maps

What a survey drive leaves behind. Two formats, from two different things.

## `voxels_<timestamp>.vdb` — the occupancy grid

Written by `voxel.sh --save-map`, through STVL's `save_grid` service. OpenVDB:
a sparse 3-D grid of the voxels the vehicle marked, at `voxel_size` (0.1 m).

```bash
./scripts/run/voxel.sh --save-map --devices 2      # banks every 120 s
./scripts/run/voxel.sh --save-map --every 60
```

`--save-map` also turns on STVL's `mapping_mode`. Without it a voxel decays
after `voxel_decay` seconds of not being seen — correct for driving, where the
world behind you is not evidence, and exactly wrong for mapping, where a loop
would fade at its start before you closed it.

That is why it is a mode and not a default: with decay off, memory only grows.

## `PCD/scans.pcd` — the raw registered cloud

Written by `fastlio2.sh --save-map`, into the vendored FAST_LIO tree because
that path is compiled in. This is every point the LiDAR returned, transformed
into the odometry frame — denser and larger than the voxel grid, and the thing
to keep if the map may be rebuilt later at a different resolution.

```bash
./scripts/run/fastlio2.sh --save-map
```

**It is written on a clean shutdown only.** Ctrl-C, and let it exit. `kill -9`
discards the entire drive with no message. To bank a long session without
stopping:

```bash
./scripts/ugv.sh bash -lc "ros2 service call /map_save std_srvs/srv/Trigger"
```

## Which one to record

Both, on a first survey. They fail differently: the PCD is the evidence and can
be re-processed, the VDB is what the planner actually reasoned about. When they
disagree, the disagreement is the finding.
