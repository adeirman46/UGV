# ugv_bringup/config

Nothing here yet. Each stage keeps its own configuration in its own package —
`ugv_localization/config/ekf.yaml`, `ugv_navigation/config/nav2.yaml`,
`ugv_semantics/config/semantics.yaml`, `ugv_terrain/config/terrain.yaml` — because the configuration and the
launch that reads it should move together.

What lives in *this* package is the part that is about the **vehicle** rather
than about any one stage: `urdf/ugv.urdf.xacro`, which says where things are
bolted, and `launch/autonomy.launch.py`, which says what runs.
