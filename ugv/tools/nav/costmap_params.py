#!/usr/bin/env python3
"""Re-key one costmap's parameters for a STANDALONE nav2_costmap_2d run.

nav2.yaml is written for the full stack, where the local costmap lives inside
controller_server and its parameters sit under `local_costmap: local_costmap:`.
Run nav2_costmap_2d on its own and the node is `costmap` in namespace
`costmap`, so neither key matches. Every parameter then falls back to its
default, global_frame becomes `map`, and the node waits forever for a transform
nobody publishes — reporting that at INFO twice a second and publishing nothing.

    costmap_params.py nav2.yaml local_costmap > /tmp/costmap.yaml
"""
import sys
import yaml


def main():
    if len(sys.argv) != 3:
        sys.exit(f"usage: {sys.argv[0]} <nav2.yaml> <local_costmap|global_costmap>")
    src, which = sys.argv[1], sys.argv[2]
    doc = yaml.safe_load(open(src))
    try:
        params = doc[which][which]["ros__parameters"]
    except KeyError:
        sys.exit(f"  {src} has no {which}:{which}:ros__parameters")
    yaml.safe_dump({"costmap": {"costmap": {"ros__parameters": params}}},
                   sys.stdout, sort_keys=False)


if __name__ == "__main__":
    main()
