#!/usr/bin/env python3
"""Generate the ARC 2026 Mapping & Autonomous arena (heightmap model + world).

The layout is traced from the organisers' top-down 3D scan ("Australian Rover
Challenge 2026 - Mapping & Autonomous", 1 m grid). Everything is in the scan's
own frame: origin at the drawn x/y axes, x right (east), y up (north), metres.

The sand arena is a raised platform (ARENA_STEP above the surrounding ground)
with a sharp slope at its edge. Inside it: rimmed craters traced from the scan,
a gently varying base surface pinned to the scan's spot heights, and small
sand ripples. The script writes

  models/arc2026_arena/            heightmap model (heightmap.png + textures)
  worlds/arc2026_world.sdf         world: arena, rocks, lander, banners, stands
  config/arc2026_lander_spawn.yaml rover pose on the lander (spawn_on_lander)

Re-run after editing the tables below:
  python3 src/perseus_simulation/tools/generate_arc2026_arena.py
Only numpy and Pillow are needed.
"""

import math
import pathlib

import numpy as np
from PIL import Image, ImageFilter

PKG = pathlib.Path(__file__).resolve().parents[1]
MODEL_DIR = PKG / "models" / "arc2026_arena"
WORLD_FILE = PKG / "worlds" / "arc2026_world.sdf"

# --- Arena geometry (metres, scan frame) -------------------------------------
# Top of the sand platform, read off the scan (the dark band around it is the
# slope down to the ground).
ARENA_X = (-12.65, 17.35)
ARENA_Y = (-3.20, 21.95)
ARENA_CORNER_R = 0.8
ARENA_STEP = 0.35        # platform height above the surrounding ground
EDGE_SLOPE_W = 0.40      # horizontal run of the edge slope (sharp, ~40 deg)

# Heightmap extent: square, centred on the arena, with ground around it.
HM_CENTRE = (2.35, 11.375)
HM_SIZE = 44.0
HM_PX = 513              # gz needs 2^n + 1; 44 m / 512 = 8.6 cm cells

# --- Features traced from the scan --------------------------------------------
# Scan pixels -> metres: 62.2 px per metre, origin at pixel (825, 1550).
PX_PER_M = 62.2
ORIGIN_PX = (825.0, 1550.0)


def px(x, y):
    return ((x - ORIGIN_PX[0]) / PX_PER_M, (ORIGIN_PX[1] - y) / PX_PER_M)


# (x_px, y_px, radius_px, depth_m, rim_m). Depth is below the local surface,
# rim is how far the rim piles up above it.
CRATERS_PX = [
    (515, 665, 185, 0.45, 0.22),   # big crater, upper left
    (190, 790, 120, 0.30, 0.15),
    (860, 600, 95, 0.35, 0.18),
    (1060, 410, 90, 0.35, 0.18),
    (1080, 810, 55, 0.22, 0.12),
    (1105, 880, 50, 0.20, 0.12),
    (1265, 920, 65, 0.25, 0.14),
    (845, 1005, 60, 0.25, 0.14),
    (365, 1065, 110, 0.35, 0.18),
    (810, 1180, 55, 0.22, 0.12),
    (1020, 1265, 65, 0.25, 0.14),
    (1505, 1285, 120, 0.38, 0.20),
    (635, 1420, 70, 0.28, 0.15),
    (395, 1525, 105, 0.35, 0.18),
    (1240, 1535, 105, 0.38, 0.20),
    (1570, 945, 40, 0.15, 0.08),
    (1390, 400, 150, 0.30, 0.20),
]
# Elongated trench on the right: (x_px, y_px, rx_px, ry_px, yaw_deg, depth, rim)
ELLIPSES_PX = [
    (1560, 770, 230, 85, -3.0, 0.30, 0.18),
]
# Spot heights printed on the scan (mm), plus the origin at 0. These are
# taken as the final surface height at that point relative to the origin.
SPOT_HEIGHTS_PX = [
    (825, 1550, 0.0),
    (515, 680, 0.300),
    (850, 627, 0.500),
    (1325, 1112, 0.500),
    (175, 1515, 0.680),
    (1510, 1545, 0.300),
]
# Rocks (dark blobs with shadows in the scan): (x_px, y_px, length, width,
# height in m, yaw). Static, with a box collision of about the rock's size:
# mesh collisions against the heightmap drop the sim to ~0.04x real time.
ROCKS_PX = [
    (713, 428, 0.45, 0.35, 0.28, 1.36),
    (1107, 573, 0.50, 0.40, 0.30, -1.57),
    (768, 825, 0.35, 0.30, 0.22, 0.44),
    (570, 1147, 0.40, 0.30, 0.25, 2.62),
    (1460, 990, 0.50, 0.42, 0.32, 1.94),
    (1815, 585, 0.30, 0.25, 0.18, -2.83),
    (1648, 497, 0.28, 0.24, 0.16, 0.12),
    (1455, 1580, 0.35, 0.28, 0.22, 1.88),
    (563, 1635, 0.35, 0.30, 0.20, -2.11),
]
# Lander (models/arc2026_lander, from the props STEP): deck centre at the square
# in the scan. The ramp heads 168.5 deg (roughly west): the scan's south-west
# side turned 40 deg right, so the rover rolls off onto the flattest sand
# around (12 cm of variation over 3 m past the toe). Its deck top is LANDER_DECK_TOP above the
# ground; config/arc2026_lander_spawn.yaml gets the rover pose on the deck,
# facing down the ramp, for spawn_on_lander:=true.
LANDER_PX = (1260, 1165)
LANDER_YAW = math.radians(28.5 + 180.0 - 40.0)
LANDER_DECK_TOP = 0.653
SPAWN_CLEARANCE = 0.35   # same as initial_pose_z above flat ground
SPAWN_FILE = PKG / "config" / "arc2026_lander_spawn.yaml"

# Sponsor banner fence on the outer ground, enclosing the whole area (the sand
# pit plus its surroundings). Logos come from the old world's banner strip.
FENCE_X = (-16.0, 20.7)
FENCE_Y = (-9.0, 27.75)
BANNER_W, BANNER_H, BANNER_GAP = 2.4, 0.8, 0.05
BANNER_LIFT = 0.05       # bottom edge above the ground
LOGO_STRIP = PKG / "models" / "perseus_arc_world" / "textures" / "arc_logo.png"
LOGO_SPANS = [(12, 97), (205, 300), (423, 517), (642, 719), (850, 916)]  # px

# Two small grandstands in the middle of the north (long) side, split by a
# walkway, facing south onto the pit, with big trees behind them; that side
# has no banners.
STAND_X = 2.35           # centre of the pair (middle of the walkway)
WALKWAY_W = 1.6
STAND_Y = 23.2           # front edge (pit slope ends at about 22.35)
STAND_LEN = 9.0
STAND_TIERS = 5
STAND_RISE, STAND_TREAD = 0.40, 0.75

# Oak trees (models/oak_tree, the Fuel model at 1.8x: ~12 m tall, ~19 m
# canopy) behind the stands.
TREES_X = [-13.0, -5.0, 2.35, 9.7, 17.7]
TREES_Y = 31.0

SEED = 2026
RIM_GAIN = 1.5           # the photo's rims pile up higher than the scan suggests


# --- Surface ------------------------------------------------------------------
def crater(dx, dy, r_or_rx, ry, yaw, depth, rim):
    """Bowl of `depth` below the local surface with a raised rim."""
    c, s = math.cos(-yaw), math.sin(-yaw)
    u = (c * dx - s * dy) / r_or_rx
    v = (s * dx + c * dy) / ry
    q = np.sqrt(u * u + v * v)
    bowl = np.where(q < 1.0, -depth * np.clip(1.0 - q * q, 0.0, None) ** 1.5, 0.0)
    w = 0.22 + 0.18 * (q > 1.0)          # steep inner rim, longer outer apron
    return bowl + RIM_GAIN * rim * np.exp(-(((q - 1.0) / w) ** 2))


def craters_at(x, y):
    z = np.zeros(np.broadcast(x, y).shape)
    for cx, cy, cr, d, rim in CRATERS_PX:
        (mx, my), r = px(cx, cy), cr / PX_PER_M
        z += crater(x - mx, y - my, r, r, 0.0, d, rim)
    for cx, cy, rx, ry, yaw, d, rim in ELLIPSES_PX:
        mx, my = px(cx, cy)
        z += crater(x - mx, y - my, rx / PX_PER_M, ry / PX_PER_M,
                    math.radians(yaw), d, rim)
    return z


def base_surface(x, y):
    """Smooth surface through the spot heights: plane + Gaussian RBF."""
    pts = np.array([px(a, b) for a, b, _ in SPOT_HEIGHTS_PX])
    h = np.array([z for *_, z in SPOT_HEIGHTS_PX])
    h = h - craters_at(pts[:, 0], pts[:, 1])   # craters are added on top
    A = np.c_[pts, np.ones(len(pts))]
    plane, *_ = np.linalg.lstsq(A, h, rcond=None)
    res = h - A @ plane
    sigma = 5.0
    K = np.exp(-((pts[:, None] - pts[None]) ** 2).sum(-1) / (2 * sigma**2))
    wts = np.linalg.solve(K + 1e-6 * np.eye(len(pts)), res)
    z = plane[0] * x + plane[1] * y + plane[2]
    for (px_, py_), w in zip(pts, wts):
        z = z + w * np.exp(-((x - px_) ** 2 + (y - py_) ** 2) / (2 * sigma**2))
    return z


def smooth_noise(shape, cell_px, rng):
    """Band-limited noise in [-1, 1] with features about `cell_px` wide."""
    f = np.fft.fft2(rng.standard_normal(shape))
    ky = np.fft.fftfreq(shape[0])[:, None]
    kx = np.fft.fftfreq(shape[1])[None, :]
    f *= np.exp(-((kx**2 + ky**2) * (cell_px**2) * 2.0))
    n = np.real(np.fft.ifft2(f))
    return n / np.abs(n).max()


def platform_mask(x, y):
    """1 on the sand platform, 0 on the ground, smoothstep down the slope."""
    hx = (ARENA_X[1] - ARENA_X[0]) / 2 - ARENA_CORNER_R
    hy = (ARENA_Y[1] - ARENA_Y[0]) / 2 - ARENA_CORNER_R
    cx, cy = sum(ARENA_X) / 2, sum(ARENA_Y) / 2
    qx, qy = np.abs(x - cx) - hx, np.abs(y - cy) - hy
    sd = (np.hypot(np.maximum(qx, 0), np.maximum(qy, 0))
          + np.minimum(np.maximum(qx, qy), 0) - ARENA_CORNER_R)
    t = np.clip(sd / EDGE_SLOPE_W, 0.0, 1.0)  # 0 at the top edge, 1 at foot
    return 1.0 - t * t * (3 - 2 * t), sd


def build_heightmap():
    rng = np.random.default_rng(SEED)
    half = HM_SIZE / 2
    lin = np.linspace(-half, half, HM_PX)
    x = HM_CENTRE[0] + lin[None, :]
    y = HM_CENTRE[1] - lin[:, None]           # image row 0 = north (+y)
    x, y = np.broadcast_arrays(x, y)

    base = base_surface(x, y)
    m, sd = platform_mask(x, y)
    cell = HM_SIZE / (HM_PX - 1)
    ripples = 0.025 * smooth_noise(x.shape, 0.6 / cell, rng)
    lumps = 0.04 * smooth_noise(x.shape, 2.5 / cell, rng)
    # Keep the craters and ripples off the slope so the edge stays crisp.
    inner = np.clip(-sd / 0.6, 0.0, 1.0)
    sand = base + inner * (craters_at(x, y) + ripples + lumps)
    ground = base - ARENA_STEP + 0.01 * smooth_noise(x.shape, 1.0 / cell, rng)
    return x, y, m * sand + (1.0 - m) * ground


# --- Texture ------------------------------------------------------------------
def write_sand_texture(path):
    """Seamless sand from the old world's photo (Moon_DEM sand.jpg).

    The photo shades from grey to orange across its width, which shows up as a
    checkerboard when tiled. Divide out that large-scale shading (keeping the
    grain), then mirror it 2x2 so opposite edges match.
    """
    src = Image.open(PKG / "models" / "Moon_DEM" / "materials" / "textures"
                     / "sand.jpg").convert("RGB")
    img = np.asarray(src, float)
    low = np.asarray(src.filter(ImageFilter.GaussianBlur(120)), float)
    flat = img / np.maximum(low, 1) * img.reshape(-1, 3).mean(0)
    flat = np.clip(flat, 0, 255).astype(np.uint8)
    top = np.concatenate([flat, flat[:, ::-1]], 1)
    tile = np.concatenate([top, top[::-1]], 0)
    Image.fromarray(tile).resize((2048, 1536), Image.LANCZOS).save(path, quality=90)


def write_banner_textures(tex):
    """One white banner image per sponsor logo cropped from the strip."""
    strip = Image.open(LOGO_STRIP).convert("RGB")
    names = []
    for k, (x0, x1) in enumerate(LOGO_SPANS):
        logo = strip.crop((x0 - 6, 0, x1 + 6, strip.height))
        scale = min(0.8 * 768 / logo.width, 0.75 * 256 / logo.height)
        logo = logo.resize((int(logo.width * scale), int(logo.height * scale)),
                           Image.LANCZOS)
        banner = Image.new("RGB", (768, 256), (255, 255, 255))
        banner.paste(logo, ((768 - logo.width) // 2, (256 - logo.height) // 2))
        names.append(f"banner_{k}.png")
        banner.save(tex / names[-1])
    return names


def banner_fence_sdf(height_at, names):
    """Static model: banner panels around FENCE_X/Y, logos facing inwards."""
    step = BANNER_W + BANNER_GAP
    (x0, x1), (y0, y1) = FENCE_X, FENCE_Y
    # (start, direction, length, yaw so the box's -y face looks inwards)
    sides = [((x0, y0), (1, 0), x1 - x0, 0.0),            # south, faces north
             ((x1, y0), (0, 1), y1 - y0, math.pi / 2),    # east, faces west
             # north side: grandstand instead of banners
             ((x0, y1), (0, -1), y1 - y0, -math.pi / 2)]  # west, faces east
    links, k = [], 0
    for (sx, sy), (dx, dy), length, yaw in sides:
        n = int(length // step)
        pad = (length - n * step + BANNER_GAP) / 2
        for i in range(n):
            t = pad + i * step + BANNER_W / 2
            x, y = sx + dx * t, sy + dy * t
            z = height_at(x, y) + BANNER_LIFT + BANNER_H / 2
            tex = names[k % len(names)]
            links.append(f"""
      <link name="banner_{k}">
        <pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.4f}</pose>
        <collision name="c"><geometry><box><size>{BANNER_W} 0.03 {BANNER_H}</size></box></geometry></collision>
        <visual name="v">
          <geometry><box><size>{BANNER_W} 0.03 {BANNER_H}</size></box></geometry>
          <material>
            <diffuse>1 1 1 1</diffuse><ambient>1 1 1 1</ambient><specular>0.1 0.1 0.1 1</specular>
            <emissive>0.5 0.5 0.5 1</emissive>
            <pbr><metal><albedo_map>model://arc2026_arena/materials/textures/{tex}</albedo_map>
              <emissive_map>model://arc2026_arena/materials/textures/{tex}</emissive_map><roughness>0.8</roughness></metal></pbr>
          </material>
        </visual>
      </link>""")
            k += 1
    return f"""
    <model name="sponsor_banners">
      <static>true</static>{''.join(links)}
    </model>
"""


def grandstand_sdf(height_at, centre_x, model_name):
    """Stepped aluminium bleachers with red seat planks and a back rail."""
    alu, dark, red = "0.72 0.72 0.74 1", "0.35 0.35 0.38 1", "0.70 0.10 0.10 1"
    depth = STAND_TIERS * STAND_TREAD
    xs = np.linspace(centre_x - STAND_LEN / 2, centre_x + STAND_LEN / 2, 7)
    ys = np.linspace(STAND_Y, STAND_Y + depth, 5)
    ground = [height_at(x, y) for x in xs for y in ys]
    base, low = max(ground), min(ground)
    L = STAND_LEN
    parts = []

    def box(name, cx, cy, cz, sx, sy, sz, col):
        parts.append((name, cx, cy, cz, sx, sy, sz, col))

    # skirt from the lowest ground up to the base so nothing floats
    box("skirt", centre_x, STAND_Y + depth / 2, (low - 0.05 + base) / 2,
        L, depth, base - low + 0.05, dark)
    for i in range(STAND_TIERS):
        y_front = STAND_Y + i * STAND_TREAD
        top = base + (i + 1) * STAND_RISE
        box(f"riser{i}", centre_x, y_front + 0.015, top - STAND_RISE / 2,
            L, 0.03, STAND_RISE, dark)
        # solid step body so the stand reads as a block and lidar sees it
        box(f"step{i}", centre_x, y_front + (depth - i * STAND_TREAD) / 2,
            top - STAND_RISE / 2, L - 0.02, depth - i * STAND_TREAD - 0.04,
            STAND_RISE - 0.02, alu)
        box(f"seat{i}", centre_x, y_front + 0.25, top + 0.03, L - 0.3, 0.30,
            0.06, red)
        for side, ex in (("w", centre_x - L / 2), ("e", centre_x + L / 2)):
            box(f"end{side}{i}", ex, y_front + (depth - i * STAND_TREAD) / 2,
                base + (i + 1) * STAND_RISE / 2, 0.06,
                depth - i * STAND_TREAD, (i + 1) * STAND_RISE, dark)
    rail_z = base + STAND_TIERS * STAND_RISE
    y_back = STAND_Y + depth - 0.05
    for k, px_ in enumerate(np.linspace(centre_x - L / 2, centre_x + L / 2, 6)):
        box(f"post{k}", px_, y_back, rail_z + 0.5, 0.05, 0.05, 1.0, alu)
    box("rail", centre_x, y_back, rail_z + 1.0, L, 0.05, 0.05, alu)
    box("rail_mid", centre_x, y_back, rail_z + 0.5, L, 0.04, 0.04, alu)
    links = []
    for name, cx, cy, cz, sx, sy, sz, col in parts:
        geo = f"<geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>"
        links.append(f"""
        <collision name="{name}_c"><pose>{cx:.3f} {cy:.3f} {cz:.3f} 0 0 0</pose>{geo}</collision>
        <visual name="{name}_v"><pose>{cx:.3f} {cy:.3f} {cz:.3f} 0 0 0</pose>{geo}
          <material><diffuse>{col}</diffuse><ambient>{col}</ambient><specular>0.2 0.2 0.2 1</specular></material>
        </visual>""")
    return f"""
    <model name="{model_name}">
      <static>true</static>
      <link name="link">{''.join(links)}
      </link>
    </model>
"""


# --- SDF ----------------------------------------------------------------------
MODEL_SDF = """<?xml version="1.0"?>
<!-- Generated by tools/generate_arc2026_arena.py - edit that, not this. -->
<sdf version="1.9">
  <model name="arc2026_arena">
    <static>true</static>
    <!-- The heightmap offset lives in the model pose: dartsim ignores the
         heightmap's own <pos> and centres it on the model origin at z = 0. -->
    <pose>{cx} {cy} {zmin:.4f} 0 0 0</pose>
    <link name="terrain">
      <collision name="collision">
        <geometry>
          <heightmap>
            <uri>model://arc2026_arena/heightmap.png</uri>
            <size>{size} {size} {zrange:.4f}</size>
          </heightmap>
        </geometry>
        <surface>
          <friction><ode><mu>0.8</mu><mu2>0.8</mu2></ode></friction>
        </surface>
      </collision>
      <!-- Drawn as a plain mesh of the same grid: gz's ogre2 terrain renderer
           costs the lidar/cameras ~25x real time; the mesh is cheap. -->
      <visual name="visual">
        <geometry>
          <mesh><uri>model://arc2026_arena/meshes/terrain.obj</uri></mesh>
        </geometry>
      </visual>
    </link>
  </model>
</sdf>
"""

MODEL_CONFIG = """<?xml version="1.0"?>
<model>
  <name>arc2026_arena</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <description>ARC 2026 Mapping &amp; Autonomous arena, heightmap traced from
  the organisers' 3D scan. Generated by tools/generate_arc2026_arena.py.</description>
</model>
"""

WORLD_HEAD = """<?xml version="1.0"?>
<!-- Generated by tools/generate_arc2026_arena.py - edit that, not this.
     ARC 2026 Mapping & Autonomous arena. Frame = the scan's axes: origin at
     the drawn x/y arrows, x east, y north, 1 m grid. -->
<sdf version="1.9">
  <world name="arc2026_world">

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <!-- Skid-steer slip (src/skid_slip.cpp), see perseus_arc_world.world. -->
    <plugin filename="SkidSlip" name="perseus_simulation::SkidSlip">
      <yaw_efficiency>0.25</yaw_efficiency>
    </plugin>

    <physics type="ode">
      <real_time_update_rate>1000.0</real_time_update_rate>
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1</real_time_factor>
      <ode>
        <solver>
          <type>quick</type>
          <iters>150</iters>
          <precon_iters>0</precon_iters>
          <sor>1.400000</sor>
          <use_dynamic_moi_rescaling>1</use_dynamic_moi_rescaling>
        </solver>
        <constraints>
          <cfm>0.00001</cfm>
          <erp>0.2</erp>
          <contact_max_correcting_vel>2000.000000</contact_max_correcting_vel>
          <contact_surface_layer>0.01000</contact_surface_layer>
        </constraints>
      </ode>
    </physics>

    <!-- Warm sun from the south-east (it lights the grandstands' fronts),
         casting shadows the cameras can use for depth cues. -->
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>1.0 0.96 0.88 1</diffuse>
      <specular>0.35 0.33 0.3 1</specular>
      <intensity>1.15</intensity>
      <attenuation>
        <range>1000</range>
        <constant>0.9</constant>
        <linear>0.01</linear>
        <quadratic>0.001</quadratic>
      </attenuation>
      <direction>-0.4 0.3 -0.85</direction>
    </light>
    <scene>
      <ambient>0.55 0.55 0.55 1</ambient>
      <background>0.62 0.76 0.92 1</background>
      <shadows>true</shadows>
      <!-- Blue sky with clouds (gz-rendering's built-in skybox), drawn by the
           GUI and the camera sensors alike. -->
      <sky></sky>
    </scene>

    <include>
      <uri>model://arc2026_arena</uri>
    </include>

    <!-- Visible sun disk where the sun light comes from: 400 m out, 2.3 deg
         across (4x the real sun, so it reads as one). Glows, casts no shadow,
         has no collision; well beyond the lidar's range. -->
    <model name="sun_disk">
      <static>true</static>
      <pose>164.6 -112.3 344.8 0 0 0</pose>
      <link name="link">
        <visual name="v">
          <cast_shadows>false</cast_shadows>
          <geometry><sphere><radius>8.0</radius></sphere></geometry>
          <material>
            <ambient>1 0.97 0.85 1</ambient><diffuse>1 0.97 0.85 1</diffuse>
            <emissive>1 0.97 0.85 1</emissive>
          </material>
        </visual>
      </link>
    </model>
"""

ROCK = """
    <model name="rock_{i}">
      <static>true</static>
      <pose>{x:.2f} {y:.2f} {z:.3f} 0 0 {yaw:.2f}</pose>
      <link name="link">
        <collision name="collision">
          <pose>0 0 {hz:.3f} 0 0 0</pose>
          <geometry><box><size>{cl:.3f} {cw:.3f} {ch:.3f}</size></box></geometry>
        </collision>
        <visual name="visual">
          <geometry><mesh><uri>model://arc2026_arena/meshes/rock_{i}.obj</uri></mesh></geometry>
          <material>
            <ambient>0.42 0.38 0.33 1</ambient>
            <diffuse>0.42 0.38 0.33 1</diffuse>
            <specular>0.05 0.05 0.05 1</specular>
          </material>
        </visual>
      </link>
    </model>
"""


def write_mesh(x, y, z, stride=2, tile_m=(8.0, 6.0)):
    """Triangle mesh (OBJ + MTL) of every `stride`-th heightmap sample."""
    xs, ys, zs = x[::stride, ::stride], y[::stride, ::stride], z[::stride, ::stride]
    n_r, n_c = zs.shape
    cell = HM_SIZE / (n_c - 1)
    gy, gx = np.gradient(zs, cell)            # rows run -y, so dz/dy = -gy
    nrm = np.stack([-gx, gy, np.ones_like(zs)], -1)
    nrm /= np.linalg.norm(nrm, axis=-1, keepdims=True)
    mesh_dir = MODEL_DIR / "meshes"
    mesh_dir.mkdir(parents=True, exist_ok=True)
    lines = ["mtllib terrain.mtl", "o terrain"]
    lines += [f"v {a:.4f} {b:.4f} {c:.4f}" for a, b, c in
              zip(xs.ravel(), ys.ravel(), zs.ravel())]
    lines += [f"vt {a / tile_m[0]:.4f} {b / tile_m[1]:.4f}" for a, b in
              zip(xs.ravel(), ys.ravel())]
    lines += [f"vn {a:.4f} {b:.4f} {c:.4f}" for a, b, c in nrm.reshape(-1, 3)]
    idx = np.arange(n_r * n_c).reshape(n_r, n_c) + 1
    lines.append("usemtl sand")
    for r in range(n_r - 1):
        for c in range(n_c - 1):
            # row r is north of row r+1; wind counter-clockwise seen from above
            a, b_, c_, d = idx[r, c], idx[r + 1, c], idx[r + 1, c + 1], idx[r, c + 1]
            lines.append(f"f {a}/{a}/{a} {b_}/{b_}/{b_} {c_}/{c_}/{c_}")
            lines.append(f"f {a}/{a}/{a} {c_}/{c_}/{c_} {d}/{d}/{d}")
    (mesh_dir / "terrain.obj").write_text("\n".join(lines) + "\n")
    (mesh_dir / "terrain.mtl").write_text(
        "newmtl sand\nKa 1 1 1\nKd 1 1 1\nKs 0.05 0.05 0.05\nNs 4\n"
        "map_Kd ../materials/textures/sand.jpg\n")


def write_rock(path, length, width, height, rng):
    """Lumpy rock mesh: a noisy icosphere, flat-ish bottom at z = 0."""
    t = (1 + 5 ** 0.5) / 2
    v = [(-1, t, 0), (1, t, 0), (-1, -t, 0), (1, -t, 0), (0, -1, t), (0, 1, t),
         (0, -1, -t), (0, 1, -t), (t, 0, -1), (t, 0, 1), (-t, 0, -1), (-t, 0, 1)]
    f = [(0, 11, 5), (0, 5, 1), (0, 1, 7), (0, 7, 10), (0, 10, 11), (1, 5, 9),
         (5, 11, 4), (11, 10, 2), (10, 7, 6), (7, 1, 8), (3, 9, 4), (3, 4, 2),
         (3, 2, 6), (3, 6, 8), (3, 8, 9), (4, 9, 5), (2, 4, 11), (6, 2, 10),
         (8, 6, 7), (9, 8, 1)]
    verts = [np.array(p, float) / np.linalg.norm(p) for p in v]
    for _ in range(2):                         # subdivide twice -> 320 faces
        cache, nf = {}, []
        def mid(i, j):
            k = (min(i, j), max(i, j))
            if k not in cache:
                m = verts[i] + verts[j]
                verts.append(m / np.linalg.norm(m))
                cache[k] = len(verts) - 1
            return cache[k]
        for a, b, c in f:
            ab, bc, ca = mid(a, b), mid(b, c), mid(c, a)
            nf += [(a, ab, ca), (b, bc, ab), (c, ca, bc), (ab, bc, ca)]
        f = nf
    P = np.array(verts)
    P *= (1 + 0.18 * rng.standard_normal(len(P)))[:, None].clip(0.7, 1.3)
    P[:, 2] = np.maximum(P[:, 2], -0.55)       # sit on a flattened base
    P -= [0, 0, P[:, 2].min()]
    P *= [length / np.ptp(P[:, 0]), width / np.ptp(P[:, 1]),
          height / np.ptp(P[:, 2])]
    P[:, 2] -= 0.04                            # bury it a little
    # Vertex normals: area-weighted face normals (gz renders it white without).
    N = np.zeros_like(P)
    for a, b, c in f:
        fn = np.cross(P[b] - P[a], P[c] - P[a])
        N[[a, b, c]] += fn
    N /= np.linalg.norm(N, axis=1, keepdims=True)
    lines = [f"v {a:.4f} {b:.4f} {c:.4f}" for a, b, c in P]
    lines += [f"vn {a:.4f} {b:.4f} {c:.4f}" for a, b, c in N]
    lines += [f"f {a + 1}//{a + 1} {b + 1}//{b + 1} {c + 1}//{c + 1}"
              for a, b, c in f]
    path.write_text("\n".join(lines) + "\n")


def main():
    rng = np.random.default_rng(SEED)
    x, y, z = build_heightmap()
    zmin, zmax = float(z.min()), float(z.max())
    zrange = zmax - zmin
    # 8-bit: gz loads 16-bit heightmap PNGs wrongly for collision. 7 mm steps.
    img8 = np.round((z - zmin) / zrange * 255).astype(np.uint8)

    tex = MODEL_DIR / "materials" / "textures"
    tex.mkdir(parents=True, exist_ok=True)
    Image.fromarray(img8, "L").save(MODEL_DIR / "heightmap.png")
    write_sand_texture(tex / "sand.jpg")

    # The mesh uses the heights exactly as the PNG stores them.
    # ...in the model frame (see the model pose).
    write_mesh(x - HM_CENTRE[0], y - HM_CENTRE[1], img8 / 255.0 * zrange)
    (MODEL_DIR / "model.sdf").write_text(MODEL_SDF.format(
        size=HM_SIZE, zrange=zrange, cx=HM_CENTRE[0], cy=HM_CENTRE[1],
        zmin=zmin))
    (MODEL_DIR / "model.config").write_text(MODEL_CONFIG)

    def height_at(mx, my):
        half = HM_SIZE / 2
        c = (mx - HM_CENTRE[0] + half) / HM_SIZE * (HM_PX - 1)
        r = (HM_CENTRE[1] - my + half) / HM_SIZE * (HM_PX - 1)
        return float(z[int(round(r)), int(round(c))])

    out = [WORLD_HEAD]
    for i, (rx, ry, ln, wd, ht, yaw) in enumerate(ROCKS_PX):
        mx, my = px(rx, ry)
        write_rock(MODEL_DIR / "meshes" / f"rock_{i}.obj", ln, wd, ht, rng)
        out.append(ROCK.format(i=i, x=mx, y=my, z=height_at(mx, my), yaw=yaw,
                               hz=ht / 2 - 0.04, cl=0.85 * ln, cw=0.85 * wd,
                               ch=ht))
    lx, ly = px(*LANDER_PX)
    lz = height_at(lx, ly)
    out.append(f"""
    <include>
      <uri>model://arc2026_lander</uri>
      <name>lander</name>
      <pose>{lx:.3f} {ly:.3f} {lz - 0.02:.3f} 0 0 {LANDER_YAW:.4f}</pose>
    </include>
""")
    SPAWN_FILE.write_text(
        "# Generated by tools/generate_arc2026_arena.py: rover pose on the\n"
        "# lander deck in arc2026_world.sdf, facing down the ramp.\n"
        "# Used by spawn_on_lander:=true.\n"
        f"x: {lx:.3f}\ny: {ly:.3f}\n"
        f"z: {lz - 0.02 + LANDER_DECK_TOP + SPAWN_CLEARANCE:.3f}\n"
        f"yaw: {math.atan2(math.sin(LANDER_YAW), math.cos(LANDER_YAW)):.4f}\n")
    out.append(banner_fence_sdf(height_at, write_banner_textures(tex)))
    off = (STAND_LEN + WALKWAY_W) / 2
    out.append(grandstand_sdf(height_at, STAND_X - off, "grandstand_west"))
    out.append(grandstand_sdf(height_at, STAND_X + off, "grandstand_east"))
    for i, tx in enumerate(TREES_X):
        ty = TREES_Y + rng.uniform(-0.6, 0.6)
        out.append(f"""
    <include>
      <uri>model://oak_tree</uri>
      <name>tree_{i}</name>
      <pose>{tx:.2f} {ty:.2f} {height_at(tx, ty) - 0.05:.3f} 0 0 {rng.uniform(0, 6.28):.2f}</pose>
    </include>
""")
    out.append("\n  </world>\n</sdf>\n")
    WORLD_FILE.write_text("".join(out))

    print(f"heightmap {HM_PX}px over {HM_SIZE} m, z {zmin:.3f}..{zmax:.3f} m")
    print(f"surface at origin {height_at(0, 0):.3f} m")
    for a, b, h in SPOT_HEIGHTS_PX:
        mx, my = px(a, b)
        print(f"spot ({mx:6.2f},{my:6.2f}) want {h:.3f} got {height_at(mx, my):.3f}")


if __name__ == "__main__":
    main()
