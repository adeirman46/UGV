# outputs

What a run leaves behind. Data, not source — nothing in here is committed.

```
outputs/map_pcd/     point clouds from FAST-LIO2
outputs/map_voxel/   occupancy grids from STVL
```

## Recording

```bash
./scripts/run/system/fastlio2.sh --save-map              # -> map_pcd/scans.pcd
./scripts/run/system/voxel.sh    --save-map --devices 2  # -> map_voxel/voxels_*.{vdb,pcd}
./scripts/run/system/voxel.sh    --save-map --every 60
```

## Looking

```bash
./scripts/run/inspect/map.sh          # the newest recording
./scripts/run/inspect/map.sh --list   # everything recorded
```

## The two formats, and why both

`map_pcd/scans.pcd` is FAST-LIO2's registered cloud: every point the LiDAR
returned, in the odometry frame. It is the evidence, and it can be re-processed
later at any resolution.

`map_voxel/voxels_*.vdb` is what the planner actually reasoned about — 10 cm
voxels, after height filtering and decay. **It cannot be opened on this
machine**: the image ships `libopenvdb` but no `vdb_print`, no `vdb_view` and
no Python bindings, so the format is write-only here. That is why a `.pcd` of
the same grid is written beside it, and that is the file `map.sh` reads.

When the two disagree, the disagreement is the finding: a cell the LiDAR
clearly saw and the grid never marked is a height band or a transform.

## Two things that lose a whole drive

**The PCD is written on a CLEAN shutdown.** Ctrl-C and let it exit; `kill -9`
discards it silently, because the write happens in the shutdown path. To bank a
long survey without stopping:

```bash
./scripts/ugv.sh bash -lc "ros2 service call /map_save std_srvs/srv/Trigger"
```

**`--save-map` turns on STVL's `mapping_mode`.** Without it a voxel decays after
`voxel_decay` seconds of not being seen — right for driving, where the world
behind you is not evidence, and wrong for surveying, where a loop fades at its
start before you close it.
