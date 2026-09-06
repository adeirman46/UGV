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
        # Six octaves, and a RIDGED fold on the coarse ones.
        #
        # Plain value noise gives rolling downland: smooth, symmetric, English.
        # Indonesian ground is volcanic — steep-sided ridges with narrow valleys
        # between them — and 1 - |2n - 1| turns each smooth octave into a crease,
        # which is what produces a ridgeline instead of a dome.
        #
        # The two finest octaves stay smooth: creases all the way down make
        # gravel, not terrain, and the LiDAR would return noise from it.
        self.grids = []
        for octave in range(6):
            n = 3 << octave
            g = [[self.rng.random() for _ in range(n + 1)] for _ in range(n + 1)]
            self.grids.append((n, g, 0.5 ** octave, octave < 4))

    @staticmethod
    def _smooth(t):
        return t * t * (3 - 2 * t)

    def height01(self, u, v):
        """u, v in [0,1] -> height in [0,1]."""
        total = weight = 0.0
        for n, g, amp, ridged in self.grids:
            x, y = u * n, v * n
            x0, y0 = int(x), int(y)
            fx, fy = self._smooth(x - x0), self._smooth(y - y0)
            x1, y1 = min(x0 + 1, n), min(y0 + 1, n)
            a = g[y0][x0] * (1 - fx) + g[y0][x1] * fx
            b = g[y1][x0] * (1 - fx) + g[y1][x1] * fx
            val = a * (1 - fy) + b * fy
            if ridged:
                val = 1.0 - abs(2.0 * val - 1.0)
            total += val * amp
            weight += amp
        return total / weight

    def z(self, x, y):
        """World metres -> the height GAZEBO will render, not the one I meant.

        Two corrections, both measured rather than assumed — by dropping spheres
        at known (x, y) in the loaded world and reading where they came to rest:

          The image's Y runs the OTHER WAY. Row 0 is +Y, so v has to be flipped.
          Without it every object sat at the height of its mirror image about the
          x axis: at (0, +40) the ground is 5.75 m and the trees were placed at
          2.88, which is the value for (0, -40). That is what "floating trees"
          was — and half of them were buried instead.

          The <pos> offset is NOT applied to the collision surface. A heightmap
          maps 0..255 onto 0..size_z, and the terrain sits entirely above zero.
          Subtracting relief/2 here put everything 4.5 m under the ground.
        """
        u = (x + self.size / 2) / self.size
        v = (y + self.size / 2) / self.size
        u = min(max(u, 0.0), 1.0)
        v = min(max(v, 0.0), 1.0)

        # Bilinear over the QUANTISED grid, not the continuous fractal.
        #
        # Gazebo reads 8-bit pixels and interpolates between them. Sampling the
        # underlying function instead leaves an error of the quantisation step
        # plus whatever the fractal does between pixels — measured at up to
        # 0.60 m on this terrain, which is a visibly floating tree. Reading the
        # same grid makes the two agree by construction.
        if not hasattr(self, "grid"):
            return self.height01(u, 1.0 - v) * self.relief
        n = self.px - 1
        fx, fy = u * n, (1.0 - v) * n
        x0, y0 = int(fx), int(fy)
        x1, y1 = min(x0 + 1, n), min(y0 + 1, n)
        tx, ty = fx - x0, fy - y0
        a = self.grid[y0][x0] * (1 - tx) + self.grid[y0][x1] * tx
        b = self.grid[y1][x0] * (1 - tx) + self.grid[y1][x1] * tx
        return (a * (1 - ty) + b * ty) / 255.0 * self.relief

    def write_png(self, path, px):
        """8-bit greyscale.

        Not 16-bit. Fortress reads a heightmap through its own Image class, and
        a 16-bit greyscale PNG made it index past the end of the buffer — the
        world loaded and then printed "Image: Coordinates out of range" once per
        row, forever, with a terrain that was not there.

        8-bit costs resolution: 256 levels over `relief` metres, so 9 m of
        relief quantises to 35 mm steps. That is below the LiDAR's own noise
        and far below anything the vehicle can feel.
        """
        rows = []
        grid = []
        for j in range(px):
            row = bytearray()
            for i in range(px):
                h = self.height01(i / (px - 1), j / (px - 1))
                row.append(int(h * 255))
            rows.append(bytes(row))
            grid.append(list(row))
        # Kept, because z() must sample exactly what Gazebo samples — see there.
        self.grid = grid
        self.px = px
        raw = b"".join(b"\x00" + r for r in rows)

        def chunk(tag, data):
            c = tag + data
            return struct.pack(">I", len(data)) + c + struct.pack(">I", zlib.crc32(c))

        png = (b"\x89PNG\r\n\x1a\n"
               + chunk(b"IHDR", struct.pack(">IIBBBBB", px, px, 8, 0, 0, 0, 0))
               + chunk(b"IDAT", zlib.compress(raw, 9))
               + chunk(b"IEND", b""))
        Path(path).write_bytes(png)


def write_terrain_obj(path, terrain, size, n):
    """The ground as a MESH, with per-slope materials.

    A heightmap was tried first and abandoned. Gazebo maps its image to metres
    by a rule this never managed to reproduce: probes dropped at known points
    rested 2 to 3 m below where the same function said the ground was, and not
    by a constant or a ratio. Every object placed by that function floated or
    sank by that much, and no amount of measuring closed it.

    A mesh has no such rule. The vertices ARE the height, collision and visual
    are the same triangles, and an object placed at f(x, y) sits exactly on the
    surface — because the surface is f.

    Faces are coloured by slope: grass where it is walkable, rock where it is
    steep, dirt in between. That is not decoration. It is the visual cue the
    camera segmentation has to learn from, and a single flat green teaches it
    nothing about ground it can and cannot drive on.
    """
    import math
    step = size / n
    half = size / 2.0

    def h(i, j):
        return terrain.z(-half + i * step, -half + j * step)

    lines = ["# generated by make_forest.py — do not edit",
             f"mtllib {Path(path).stem}.mtl"]
    for j in range(n + 1):
        for i in range(n + 1):
            lines.append(f"v {-half + i*step:.3f} {-half + j*step:.3f} {h(i,j):.3f}")
    # One UV per vertex, tiled so the texture repeats rather than stretching
    # a 64 px image over 100 m.
    for j in range(n + 1):
        for i in range(n + 1):
            lines.append(f"vt {i*step/6.0:.3f} {j*step/6.0:.3f}")

    # And a normal per vertex, REQUIRED: dartsim refuses a collision mesh whose
    # normal count does not match its vertex count — "does not have a normal
    # count [0] that matches its vertex count [60000]" — and the terrain then
    # fails to load at all, leaving a world with nothing to stand on.
    #
    # Central differences on the height field, which is exact enough here and
    # far cheaper than accumulating face normals.
    for j in range(n + 1):
        for i in range(n + 1):
            dzdx = (h(min(i+1, n), j) - h(max(i-1, 0), j)) / (2 * step)
            dzdy = (h(i, min(j+1, n)) - h(i, max(j-1, 0))) / (2 * step)
            m = math.sqrt(dzdx*dzdx + dzdy*dzdy + 1.0)
            lines.append(f"vn {-dzdx/m:.4f} {-dzdy/m:.4f} {1.0/m:.4f}")

    def vid(i, j):
        return j * (n + 1) + i + 1

    groups = {"grass": [], "dirt": [], "rock": []}
    for j in range(n):
        for i in range(n):
            z = [h(i, j), h(i+1, j), h(i+1, j+1), h(i, j+1)]
            # Slope from the cell's own corners — the steepest of the two
            # diagonals, which is what a vehicle would actually meet.
            drop = max(z) - min(z)
            ang = math.degrees(math.atan2(drop, step))
            g = "grass" if ang < 14 else ("dirt" if ang < 26 else "rock")
            a, b, c, d = vid(i, j), vid(i+1, j), vid(i+1, j+1), vid(i, j+1)
            groups[g].append(f"f {a}/{a}/{a} {b}/{b}/{b} {c}/{c}/{c}")
            groups[g].append(f"f {a}/{a}/{a} {c}/{c}/{c} {d}/{d}/{d}")

    for name, faces in groups.items():
        if not faces:
            continue
        lines.append(f"usemtl {name}")
        lines.extend(faces)

    Path(path).write_text("\n".join(lines) + "\n")

    # A SECOND file for collision, with one material and therefore one submesh.
    #
    # dartsim refuses a mesh split into several: "One of the submeshes [0:] in
    # ..." — and the model then fails to load at all. The visual wants the
    # groups, because that is where the slope colouring lives; physics wants
    # none of it, because a contact does not have a colour.
    flat = [l for l in lines if not l.startswith(("usemtl", "mtllib"))]
    Path(str(path).replace(".obj", "_collision.obj")).write_text(
        "# generated by make_forest.py — one material, for dartsim\n"
        + "\n".join(flat) + "\n")

    Path(path).with_suffix(".mtl").write_text(
        "# generated by make_forest.py\n"
        "newmtl grass\nKa 0.10 0.16 0.06\nKd 0.26 0.42 0.14\nKs 0 0 0\n"
        "map_Kd terrain_grass.png\n\n"
        "newmtl dirt\nKa 0.16 0.13 0.09\nKd 0.42 0.34 0.22\nKs 0 0 0\n"
        "map_Kd terrain_dirt.png\n\n"
        "newmtl rock\nKa 0.13 0.13 0.14\nKd 0.38 0.38 0.40\nKs 0 0 0\n"
        "map_Kd terrain_rock.png\n")
    return sum(len(f) for f in groups.values()) // 2


def write_rgb_png(path, px, fn):
    """A small RGB PNG, written by hand for the same reason the heightmap is.

    Gazebo's heightmap VISUAL requires at least one <texture>. With none it
    falls back to a material named `__default__`, tries to load that as a mesh,
    and prints "Invalid mesh filename extension" — for a world that then renders
    no ground at all. Fortress ships no textures of its own, so these are
    generated beside the heightmap.
    """
    rows = []
    for j in range(px):
        row = bytearray()
        for i in range(px):
            row += bytes(fn(i, j))
        rows.append(bytes(row))
    raw = b"".join(b"\x00" + r for r in rows)

    def chunk(tag, data):
        c = tag + data
        return struct.pack(">I", len(data)) + c + struct.pack(">I", zlib.crc32(c))

    Path(path).write_bytes(
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", struct.pack(">IIBBBBB", px, px, 8, 2, 0, 0, 0))
        + chunk(b"IDAT", zlib.compress(raw, 9))
        + chunk(b"IEND", b""))


def ground_textures(dirpath, rng):
    """Grass for the flats, rock for the steep parts. Noise, not photographs —
    what matters here is that the ground is not a flat colour, so a slope reads
    as a slope in the camera image the segmentation has to work on."""
    d = Path(dirpath)

    def grass(i, j):
        n = rng.randint(-16, 16)
        return (max(0, 46 + n), max(0, 74 + n), max(0, 30 + n))

    def rock(i, j):
        n = rng.randint(-20, 20)
        v = max(0, 96 + n)
        return (v, v - 4, v - 10)

    def dirt(i, j):
        n = rng.randint(-18, 18)
        return (max(0, 104 + n), max(0, 84 + n), max(0, 56 + n))

    write_rgb_png(d / "terrain_grass.png", 64, grass)
    write_rgb_png(d / "terrain_rock.png", 64, rock)
    write_rgb_png(d / "terrain_dirt.png", 64, dirt)
    return "terrain_grass.png", "terrain_rock.png"


# ── SDF fragments ───────────────────────────────────────────────────────────

# How far every object is pushed INTO the ground.
#
# Predicting the heightmap's surface exactly is not worth it: after matching
# Gazebo's quantised grid and its flipped Y, measurement still showed up to
# 0.70 m of residual on 9 m of relief — from the collision surface's own
# sampling. 0.7 m is a visibly floating tree.
#
# Burying the base by more than the worst residual removes the whole class of
# error. What is underground is not rendered and not scanned, so the cost is
# nothing; the trunk is simply made longer by the same amount.
SINK = 1.0


# Real models, downloaded from Gazebo Fuel into models/ — see the package
# README. Primitives were tried first and looked like it: green lollipops on
# brown sticks, and grey boxes for rock. A LiDAR does not care, but a CAMERA
# does, and the segmentation this simulator exists to exercise is trained on
# photographs of actual trees.
#
# Each entry is (directory, the <model name> inside its model.sdf, scale span).
# The name matters: `model://oak_tree` resolves by DIRECTORY, and the include's
# <name> has to be unique per instance or the second one silently replaces the
# first.
TREES = ["oak_tree", "pine_tree"]
# Boulders as well as stones. The Fuel rocks are roughly a metre across, which
# a tracked vehicle drives straight over — so a scaled copy of each is included
# and drawn from more often. Fortress cannot scale an <include>, so the scale
# lives in the copied model's own mesh element.
ROCKS = ["rock_1", "rock_6", "boulder_1", "boulder_1", "boulder_6", "boulder_6"]
HOUSES = ["house_1", "house_3"]


def include_model(kind, name, x, y, z, yaw):
    """One <include> of a Fuel model, sunk into the ground.

    Scaling an <include> needs the whole model scaled uniformly; Gazebo has no
    per-axis scale for an included model, so variety comes from choosing
    between species and from the range each is scaled over.
    """
    return f"""
    <include>
      <uri>model://{kind}</uri>
      <name>{name}</name>
      <static>true</static>
      <pose>{x:.2f} {y:.2f} {z:.2f} 0 0 {yaw:.3f}</pose>
    </include>"""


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
        <visual name="torso">
          <pose>0 0 {H*0.72:.2f} 0 0 0</pose>
          <geometry><box><size>{L:.2f} 0.42 {H*0.34:.2f}</size></box></geometry>
          <material><ambient>{r*0.7:.2f} {g*0.7:.2f} {b*0.7:.2f} 1</ambient>
                    <diffuse>{r:.2f} {g:.2f} {b:.2f} 1</diffuse></material>
        </visual>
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
    # 257, not 129: at 160 m that is 0.62 m per pixel instead of 1.24, which
    # halves how much a slope can move between two samples. And FIRST, because
    # write_png is what fills the grid that every placement below reads.
    t.write_png(png, 257)
    tex_grass, tex_rock = ground_textures(out.parent, rng)
    tris = write_terrain_obj(out.parent / "terrain.obj", t, a.size, int(a.size))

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
                kind = rng.choice(HOUSES)
                parts.append(include_model(kind, f"house_{i}", x, y,
                                    t.z(x, y) - 0.15, rng.uniform(0, 6.28)))
                break

    for i in range(a.trees):
        for _ in range(40):
            x, y = rng.uniform(-a.size/2.2, a.size/2.2), rng.uniform(-a.size/2.2, a.size/2.2)
            if far_enough(x, y, placed, 2.4):
                placed.append((x, y, 1.5))
                kind = rng.choice(TREES)
                parts.append(include_model(kind, f"tree_{i}", x, y,
                                    t.z(x, y) - 0.30, rng.uniform(0, 6.28)))
                break

    for i in range(a.rocks):
        for _ in range(30):
            x, y = rng.uniform(-a.size/2.2, a.size/2.2), rng.uniform(-a.size/2.2, a.size/2.2)
            if far_enough(x, y, placed, 3.0):
                placed.append((x, y, 1.0))
                kind = rng.choice(ROCKS)
                parts.append(include_model(kind, f"rock_{i}", x, y,
                                    t.z(x, y) - 0.25, rng.uniform(0, 6.28)))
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
    <!-- IGNITION names, not gz. Humble's ros_gz is built against Gazebo
         FORTRESS, whose binary is `ign gazebo` 6.x and whose plugins are
         libignition-gazebo-*-system with the ignition::gazebo::systems
         namespace. The gz-sim-* spelling is Garden and later: Fortress loads
         none of it, reports "Failed to load system plugin", and then runs a
         world with no physics, no sensors and no explanation. -->
    <plugin filename="ignition-gazebo-physics-system" name="ignition::gazebo::systems::Physics"/>
    <plugin filename="ignition-gazebo-user-commands-system" name="ignition::gazebo::systems::UserCommands"/>
    <plugin filename="ignition-gazebo-scene-broadcaster-system" name="ignition::gazebo::systems::SceneBroadcaster"/>
    <plugin filename="ignition-gazebo-sensors-system" name="ignition::gazebo::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="ignition-gazebo-imu-system" name="ignition::gazebo::systems::Imu"/>
    <plugin filename="ignition-gazebo-navsat-system" name="ignition::gazebo::systems::NavSat"/>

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
    <!-- A MESH, not a heightmap. Gazebo's heightmap maps its image to metres
         by a rule this never reproduced — probes rested 2 to 3 m below where
         the placement function said the ground was — so every tree floated or
         sank by that much. Here the vertices ARE the height, collision and
         visual are the same triangles, and an object at f(x, y) sits on the
         surface because the surface IS f. -->
    <model name="terrain">
      <static>true</static>
      <link name="l">
        <collision name="c">
          <geometry><mesh><uri>terrain_collision.obj</uri></mesh></geometry>
        </collision>
        <visual name="v">
          <geometry><mesh><uri>terrain.obj</uri></mesh></geometry>
        </visual>
      </link>
    </model>
{"".join(parts)}
  </world>
</sdf>
"""
    out.write_text(world)

    # The launch cannot compute this: it does not have the terrain. Writing it
    # here means the vehicle is placed just above the ground it will stand on,
    # rather than dropped from a guess and left to bounce.
    (out.parent / "spawn.yaml").write_text(
        "# generated by make_forest.py\n"
        f"spawn_z: {t.z(0.0, 0.0) + 1.2:.3f}\n")
    print(f"  {out}")
    print(f"  terrain.obj  {tris:,} triangles at 1 m")
    print(f"  {a.trees} trees, {a.rocks} rocks, {a.houses} buildings, {a.animals} animals")
    print(f"  {a.size} x {a.size} m, {a.slope} m of relief, {a.clear} m clear at the origin")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="forest.sdf")
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--size", type=float, default=100.0, help="metres square")
    ap.add_argument("--slope", type=float, default=14.0, help="metres of relief")
    ap.add_argument("--trees", type=int, default=110)
    ap.add_argument("--rocks", type=int, default=34)
    ap.add_argument("--houses", type=int, default=3)
    ap.add_argument("--animals", type=int, default=3)
    ap.add_argument("--clear", type=float, default=9.0,
                    help="radius kept empty at the origin, where the vehicle spawns")
    build(ap.parse_args())


if __name__ == "__main__":
    main()
