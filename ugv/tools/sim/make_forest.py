#!/usr/bin/env python3
"""Generate a forest world for Gazebo: terrain, trees, rocks, buildings, animals.

Generated rather than written by hand. A convincing forest is a few hundred
objects, and a few hundred objects is several thousand lines of SDF — which
nobody reviews, nobody edits, and which cannot be re-rolled when the layout
turns out to be too easy or too cruel. A seed and a handful of densities can.

    make_forest.py --out worlds/forest.sdf --seed 7
    make_forest.py --trees 400 --slope 12 --animals 6

Everything is placed on the heightmap, so a tree stands ON the hill rather than
through it: the same fractal that writes the PNG is sampled for each object's z.
"""
import argparse
import math
import random
import struct
import zlib
from pathlib import Path

# ── Terrain ─────────────────────────────────────────────────────────────────
# Value noise summed over octaves. Not Perlin — this is smooth enough for
# ground at 1 m resolution, and it has no dependency to install.

class Terrain:
    def __init__(self, seed, size_m, relief_m):
        self.rng = random.Random(seed)
        self.size = size_m
        self.relief = relief_m
        self.grids = []
        for octave in range(4):
            n = 4 << octave
            g = [[self.rng.random() for _ in range(n + 1)] for _ in range(n + 1)]
            self.grids.append((n, g, 0.5 ** octave))

    @staticmethod
    def _smooth(t):
        return t * t * (3 - 2 * t)

    def height01(self, u, v):
        """u, v in [0,1] -> height in [0,1]."""
        total = weight = 0.0
        for n, g, amp in self.grids:
            x, y = u * n, v * n
            x0, y0 = int(x), int(y)
            fx, fy = self._smooth(x - x0), self._smooth(y - y0)
            x1, y1 = min(x0 + 1, n), min(y0 + 1, n)
            a = g[y0][x0] * (1 - fx) + g[y0][x1] * fx
            b = g[y1][x0] * (1 - fx) + g[y1][x1] * fx
            total += (a * (1 - fy) + b * fy) * amp
            weight += amp
        return total / weight

    def z(self, x, y):
        """World metres -> height in metres."""
        u = (x + self.size / 2) / self.size
        v = (y + self.size / 2) / self.size
        return (self.height01(min(max(u, 0), 1), min(max(v, 0), 1)) - 0.5) * self.relief

    def write_png(self, path, px):
        """16-bit greyscale, which is what Gazebo's heightmap wants."""
        rows = []
        for j in range(px):
            row = bytearray()
            for i in range(px):
                h = self.height01(i / (px - 1), j / (px - 1))
                row += struct.pack(">H", int(h * 65535))
            rows.append(bytes(row))
        raw = b"".join(b"\x00" + r for r in rows)

        def chunk(tag, data):
            c = tag + data
            return struct.pack(">I", len(data)) + c + struct.pack(">I", zlib.crc32(c))

        png = (b"\x89PNG\r\n\x1a\n"
               + chunk(b"IHDR", struct.pack(">IIBBBBB", px, px, 16, 0, 0, 0, 0))
               + chunk(b"IDAT", zlib.compress(raw, 9))
               + chunk(b"IEND", b""))
        Path(path).write_bytes(png)


# ── SDF fragments ───────────────────────────────────────────────────────────

def tree(name, x, y, z, h, r, lean, rng):
    """Trunk plus two canopy blobs. Collision on the TRUNK only.

    A canopy the vehicle collides with makes every wooded route impassable,
    which is not what a forest is: you drive between trunks and through leaves.
    The LiDAR still returns the canopy — it is visual geometry — so perception
    sees what it would really see while the physics stays drivable.
    """
    cr = r * rng.uniform(5.0, 7.5)
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{x:.2f} {y:.2f} {z:.2f} {lean[0]:.3f} {lean[1]:.3f} 0</pose>
      <link name="l">
        <collision name="trunk_c">
          <pose>0 0 {h/2:.2f} 0 0 0</pose>
          <geometry><cylinder><radius>{r:.3f}</radius><length>{h:.2f}</length></cylinder></geometry>
        </collision>
        <visual name="trunk">
          <pose>0 0 {h/2:.2f} 0 0 0</pose>
          <geometry><cylinder><radius>{r:.3f}</radius><length>{h:.2f}</length></cylinder></geometry>
          <material><ambient>0.20 0.13 0.08 1</ambient><diffuse>0.28 0.18 0.10 1</diffuse></material>
        </visual>
        <visual name="canopy_a">
          <pose>0 0 {h*0.82:.2f} 0 0 0</pose>
          <geometry><sphere><radius>{cr:.2f}</radius></sphere></geometry>
          <material><ambient>0.06 0.16 0.05 1</ambient><diffuse>0.10 0.30 0.08 1</diffuse></material>
        </visual>
        <visual name="canopy_b">
          <pose>{cr*0.3:.2f} {cr*0.2:.2f} {h*1.03:.2f} 0 0 0</pose>
          <geometry><sphere><radius>{cr*0.72:.2f}</radius></sphere></geometry>
          <material><ambient>0.07 0.19 0.06 1</ambient><diffuse>0.12 0.34 0.09 1</diffuse></material>
        </visual>
      </link>
    </model>"""


def rock(name, x, y, z, s, rng):
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{x:.2f} {y:.2f} {z - s*0.25:.2f} {rng.uniform(0,0.4):.2f} {rng.uniform(0,0.4):.2f} {rng.uniform(0,6.2):.2f}</pose>
      <link name="l">
        <collision name="c"><geometry><box><size>{s:.2f} {s*rng.uniform(.7,1.3):.2f} {s*rng.uniform(.6,1.1):.2f}</size></box></geometry></collision>
        <visual name="v">
          <geometry><box><size>{s:.2f} {s*rng.uniform(.7,1.3):.2f} {s*rng.uniform(.6,1.1):.2f}</size></box></geometry>
          <material><ambient>0.28 0.28 0.30 1</ambient><diffuse>0.42 0.42 0.44 1</diffuse></material>
        </visual>
      </link>
    </model>"""


def house(name, x, y, z, w, d, h, yaw):
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{x:.2f} {y:.2f} {z:.2f} 0 0 {yaw:.3f}</pose>
      <link name="l">
        <collision name="c">
          <pose>0 0 {h/2:.2f} 0 0 0</pose>
          <geometry><box><size>{w:.2f} {d:.2f} {h:.2f}</size></box></geometry>
        </collision>
        <visual name="walls">
          <pose>0 0 {h/2:.2f} 0 0 0</pose>
          <geometry><box><size>{w:.2f} {d:.2f} {h:.2f}</size></box></geometry>
          <material><ambient>0.45 0.42 0.38 1</ambient><diffuse>0.72 0.68 0.60 1</diffuse></material>
        </visual>
        <visual name="roof">
          <pose>0 0 {h + 0.55:.2f} 0 0 0</pose>
          <geometry><box><size>{w*1.14:.2f} {d*1.14:.2f} 1.1</size></box></geometry>
          <material><ambient>0.24 0.10 0.07 1</ambient><diffuse>0.42 0.16 0.11 1</diffuse></material>
        </visual>
      </link>
    </model>"""


def animal(name, waypoints, speed, rng):
    """A quadruped walking a closed loop, with geometry the LiDAR can return.

    An <actor> with only a <skin> is a mesh reference and nothing else: no link,
    no collision, and — the part that matters — nothing for a range sensor to
    hit. The whole reason for putting animals in a forest is to test a costmap
    against something that MOVES and then has to be cleared, and an obstacle no
    sensor can see tests none of that.

    So this is an explicit link: a body, a head and four legs, sized like a deer.
    Gazebo animates the actor's pose along the trajectory and the geometry goes
    with it.
    """
    L = rng.uniform(1.1, 1.6)          # body length
    H = rng.uniform(0.75, 1.05)        # shoulder height
    hue = rng.choice([(0.30, 0.20, 0.12), (0.22, 0.16, 0.12), (0.38, 0.28, 0.18)])
    r, g, b = hue

    legs = []
    for i, (lx, ly) in enumerate([(L*0.32, 0.16), (L*0.32, -0.16),
                                  (-L*0.32, 0.16), (-L*0.32, -0.16)]):
        legs.append(f"""
        <collision name="leg{i}_c">
          <pose>{lx:.2f} {ly:.2f} {H*0.3:.2f} 0 0 0</pose>
          <geometry><cylinder><radius>0.045</radius><length>{H*0.6:.2f}</length></cylinder></geometry>
        </collision>
        <visual name="leg{i}">
          <pose>{lx:.2f} {ly:.2f} {H*0.3:.2f} 0 0 0</pose>
          <geometry><cylinder><radius>0.045</radius><length>{H*0.6:.2f}</length></cylinder></geometry>
          <material><ambient>{r*0.7:.2f} {g*0.7:.2f} {b*0.7:.2f} 1</ambient>
                    <diffuse>{r:.2f} {g:.2f} {b:.2f} 1</diffuse></material>
        </visual>""")

    pts, t = [], 0.0
    for (x, y, z) in waypoints + [waypoints[0]]:
        pts.append(f'          <waypoint><time>{t:.1f}</time>'
                   f'<pose>{x:.2f} {y:.2f} {z:.2f} 0 0 0</pose></waypoint>')
        t += speed
    traj = "\n".join(pts)

    return f"""
    <actor name="{name}">
      <pose>{waypoints[0][0]:.2f} {waypoints[0][1]:.2f} {waypoints[0][2]:.2f} 0 0 0</pose>
      <link name="body">
        <collision name="torso_c">
          <pose>0 0 {H*0.72:.2f} 0 0 0</pose>
          <geometry><box><size>{L:.2f} 0.42 {H*0.34:.2f}</size></box></geometry>
        </collision>
        <visual name="torso">
          <pose>0 0 {H*0.72:.2f} 0 0 0</pose>
          <geometry><box><size>{L:.2f} 0.42 {H*0.34:.2f}</size></box></geometry>
          <material><ambient>{r*0.7:.2f} {g*0.7:.2f} {b*0.7:.2f} 1</ambient>
                    <diffuse>{r:.2f} {g:.2f} {b:.2f} 1</diffuse></material>
        </visual>
        <collision name="head_c">
          <pose>{L*0.62:.2f} 0 {H*0.95:.2f} 0 0.5 0</pose>
          <geometry><box><size>0.34 0.20 0.22</size></box></geometry>
        </collision>
        <visual name="head">
          <pose>{L*0.62:.2f} 0 {H*0.95:.2f} 0 0.5 0</pose>
          <geometry><box><size>0.34 0.20 0.22</size></box></geometry>
          <material><ambient>{r*0.7:.2f} {g*0.7:.2f} {b*0.7:.2f} 1</ambient>
                    <diffuse>{r:.2f} {g:.2f} {b:.2f} 1</diffuse></material>
        </visual>{"".join(legs)}
      </link>
      <script>
        <loop>true</loop>
        <auto_start>true</auto_start>
        <delay_start>{rng.uniform(0, 4):.1f}</delay_start>
        <trajectory id="0" type="walk">
{traj}
        </trajectory>
      </script>
    </actor>"""


# ── World ───────────────────────────────────────────────────────────────────

def build(a):
    rng = random.Random(a.seed)
    t = Terrain(a.seed, a.size, a.slope)
    out = Path(a.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    png = out.parent / "forest_heightmap.png"
    t.write_png(png, 129)          # 2^n + 1, which is what gazebo wants

    # Nothing within `clear` of the origin: the vehicle spawns there, and a tree
    # inside the hull is a simulation that explodes on the first physics step.
    def far_enough(x, y, placed, gap):
        if math.hypot(x, y) < a.clear:
            return False
        return all(math.hypot(x - px, y - py) > gap for px, py, _ in placed)

    placed, parts = [], []

    for i in range(a.houses):
        for _ in range(60):
            x, y = rng.uniform(-a.size/2.4, a.size/2.4), rng.uniform(-a.size/2.4, a.size/2.4)
            if far_enough(x, y, placed, 14):
                placed.append((x, y, 7))
                parts.append(house(f"house_{i}", x, y, t.z(x, y),
                                   rng.uniform(5, 9), rng.uniform(4, 7),
                                   rng.uniform(2.6, 3.6), rng.uniform(0, 6.28)))
                break

    for i in range(a.trees):
        for _ in range(40):
            x, y = rng.uniform(-a.size/2.2, a.size/2.2), rng.uniform(-a.size/2.2, a.size/2.2)
            if far_enough(x, y, placed, 2.4):
                placed.append((x, y, 1.5))
                r = rng.uniform(0.10, 0.30)
                parts.append(tree(f"tree_{i}", x, y, t.z(x, y),
                                  rng.uniform(4.0, 11.0), r,
                                  (rng.uniform(-.06, .06), rng.uniform(-.06, .06)), rng))
                break

    for i in range(a.rocks):
        for _ in range(30):
            x, y = rng.uniform(-a.size/2.2, a.size/2.2), rng.uniform(-a.size/2.2, a.size/2.2)
            if far_enough(x, y, placed, 1.6):
                placed.append((x, y, 1.0))
                parts.append(rock(f"rock_{i}", x, y, t.z(x, y), rng.uniform(0.4, 1.9), rng))
                break

    for i in range(a.animals):
        cx, cy = rng.uniform(-a.size/3, a.size/3), rng.uniform(-a.size/3, a.size/3)
        rad = rng.uniform(6, 16)
        wp = []
        for k in range(6):
            ang = k / 6 * 6.283
            x, y = cx + rad * math.cos(ang), cy + rad * math.sin(ang)
            wp.append((x, y, t.z(x, y)))
        parts.append(animal(f"animal_{i}", wp, rng.uniform(4.0, 9.0), rng))

    half = a.size / 2
    world = f"""<?xml version="1.0"?>
<!-- GENERATED by ugv/tools/sim/make_forest.py — do not edit by hand.
     seed {a.seed}  size {a.size} m  relief {a.slope} m
     {a.trees} trees  {a.rocks} rocks  {a.houses} buildings  {a.animals} animals -->
<sdf version="1.8">
  <world name="forest">
    <physics name="1ms" type="ignored">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat"/>

    <!-- PT Pindad, so a GNSS fix in simulation lands where the real one does
         and the same map tiles are useful for both. -->
    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>-6.9350497</latitude_deg>
      <longitude_deg>107.6505123</longitude_deg>
      <elevation>700</elevation>
    </spherical_coordinates>

    <scene>
      <ambient>0.55 0.57 0.60 1</ambient>
      <background>0.62 0.71 0.83 1</background>
      <grid>false</grid>
      <shadows>true</shadows>
    </scene>
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 60 0 0 0</pose>
      <diffuse>0.9 0.88 0.82 1</diffuse>
      <specular>0.25 0.25 0.25 1</specular>
      <direction>-0.4 0.3 -0.85</direction>
    </light>

    <!-- The ground is a heightmap, not a plane. Slope is the whole point: a
         tracked vehicle's traction, the LiDAR's ground return and the camera's
         projection all behave differently on a hill, and a flat world tests
         none of it. -->
    <model name="terrain">
      <static>true</static>
      <link name="l">
        <collision name="c">
          <geometry><heightmap>
            <uri>file://forest_heightmap.png</uri>
            <size>{a.size} {a.size} {a.slope}</size>
            <pos>0 0 {-a.slope/2:.2f}</pos>
          </heightmap></geometry>
        </collision>
        <visual name="v">
          <geometry><heightmap>
            <uri>file://forest_heightmap.png</uri>
            <size>{a.size} {a.size} {a.slope}</size>
            <pos>0 0 {-a.slope/2:.2f}</pos>
          </heightmap></geometry>
          <material><ambient>0.20 0.24 0.13 1</ambient><diffuse>0.32 0.38 0.20 1</diffuse></material>
        </visual>
      </link>
    </model>
{"".join(parts)}
  </world>
</sdf>
"""
    out.write_text(world)
    print(f"  {out}")
    print(f"  {png.name}  129x129, 16-bit")
    print(f"  {a.trees} trees, {a.rocks} rocks, {a.houses} buildings, {a.animals} animals")
    print(f"  {a.size} x {a.size} m, {a.slope} m of relief, {a.clear} m clear at the origin")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="forest.sdf")
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--size", type=float, default=160.0, help="metres square")
    ap.add_argument("--slope", type=float, default=9.0, help="metres of relief")
    ap.add_argument("--trees", type=int, default=260)
    ap.add_argument("--rocks", type=int, default=70)
    ap.add_argument("--houses", type=int, default=5)
    ap.add_argument("--animals", type=int, default=4)
    ap.add_argument("--clear", type=float, default=9.0,
                    help="radius kept empty at the origin, where the vehicle spawns")
    build(ap.parse_args())


if __name__ == "__main__":
    main()
