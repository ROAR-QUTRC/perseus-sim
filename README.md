# Running the Gazebo Simulation

This readme file explains how to launch the Gazebo Simulation environment and control the rover.

The environment (ROS 2 Jazzy + Gazebo) is fully managed by [pixi](https://pixi.sh),
using the [RoboStack](https://robostack.github.io/) conda channels. No system ROS
installation is required, and there is no longer a nix devshell.

> **Note:** avoid `source /opt/ros/*/setup.bash` (e.g. the `a` alias) in the
> shell you run pixi from — a system ROS leaking in conflicts with the RoboStack
> packages and crashes Gazebo. The pixi tasks defend against this automatically
> via `scripts/pixi-run.sh` (which strips any `/opt/ros/*` paths), but running
> from a clean shell is still the cleanest option.

## One-time setup

Install pixi (if you don't have it):

```
curl -fsSL https://pixi.sh/install.sh | bash
```

The first `pixi run` will download the ROS 2 / Gazebo packages and build the
workspace automatically. The default ARC 2026 world is fully local; the old
`perseus_arc_world.world` downloads rocks from Gazebo Fuel the first time — see
the note at the bottom.

## Terminal 1: Launch Simulation Environment

From the repository root:

```
pixi run sim
```

This builds the colcon workspace (incrementally) and then runs
`ros2 launch perseus_simulation perseus_sim.launch.py`. Anything after
`pixi run sim` is passed straight to `ros2 launch`:

```
pixi run sim                                   # defaults: GUI, bucket, skid slip on
pixi run sim headless:=true                    # no Gazebo window (sensors still render)
pixi run sim payload:=none                     # bare rover, no bucket
pixi run sim skid_slip:=false launch_ekf:=true
pixi run sim initial_pose_x:=5.0 initial_pose_y:=2.0 initial_pose_yaw:=1.5708
```

The same arguments work with a plain `ros2 launch` from `pixi shell` after
`source install/setup.bash`.

### Launch parameters

| Parameter | Default | Description |
| --- | --- | --- |
| `use_sim_time` | `true` | Use the simulated clock |
| `headless` | `false` | Run only the Gazebo server, no GUI; lidar and cameras still render offscreen |
| `gz_world` | `arc2026_world.sdf` | World file in `perseus_simulation/worlds` (an absolute path also works); `perseus_arc_world.world` is the old walled arena |
| `payload` | `bucket` | Payload on the rover; `none` for the bare rover |
| `bucket_controller` | `bucket_trajectory_controller` | `payload:=bucket` only. One of `none`, `bucket_trajectory_controller`, `bucket_lift_controller`, `bucket_tilt_controller`, `bucket_jaw_controller` |
| `skid_slip` | `true` | `false` drops the world's SkidSlip plugin, so the rover turns exactly as commanded |
| `launch_ekf` | `false` | Launch the EKF filter node |
| `initial_pose_x` | `0.0` | Spawn X (m), used when `random_start:=false` |
| `initial_pose_y` | `0.0` | Spawn Y (m), used when `random_start:=false` |
| `initial_pose_z` | `0.35` | Spawn Z (m) |
| `initial_pose_yaw` | `0.0` | Spawn yaw (rad), used when `random_start:=false` |
| `random_start` | `false` | Spawn at a random pose inside the Lunabotics starting zone |
| `cube_seed` | `-1` | Seed for the random positions of the 4 coloured cubes; `-1` draws a new layout each launch |
| `spawn_on_lander` | `false` | `arc2026_world.sdf` only: spawn on the lander deck, facing down its ramp. Overrides `random_start` and `initial_pose_*` |
| `random_seed` | `-1` | Seed for `random_start`; `-1` draws a new pose each launch |
| `start_margin` | `0.8` | `random_start` only: distance (m) kept from the zone's edges |

SkidSlip's strength can also be changed while the sim runs:

```
gz topic -t /skid_slip/yaw_efficiency -m gz.msgs.Double -p 'data: 0.2'
```

### Middleware

`scripts/pixi-run.sh` sets `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` (unless you
already set it) for every pixi task, because Fast DDS drops about a third of the
`/livox/lidar` clouds. Run any other ROS tool that talks to the sim (rviz,
`ros2 topic hz`, the perseus-v3 stack) with CycloneDDS as well, and in the same
`ROS_DOMAIN_ID`.

### ARC 2026 arena

The default world, `arc2026_world.sdf`, rebuilds the ARC 2026 Mapping &
Autonomous arena from the organisers' top-down 3D scan. It uses the scan's own
frame: the origin is at the drawn x/y axes, x points right (east) and y points up
(north) on the scan.

- The sand arena is about 30 x 25 m (x -12.7..17.4, y -3.2..22.0). It is a
  platform 0.35 m above the surrounding ground, with a sharp slope at its edge.
- It has 17 rimmed craters, an elongated trench, 9 rocks and the lander, all
  placed where the scan shows them. The lander is the first prop in
  `Moon Rover Props.stp`: a 1.6 x 1.6 m deck, 0.65 m high, with a 21° ramp
  facing west onto flat sand in the pit (`models/arc2026_lander`). To regenerate
  its mesh from the STEP, run this from the repository root:

  ```
  flatpak run --command=freecadcmd org.freecad.FreeCAD -c \
    "exec(open('src/perseus_simulation/tools/convert_arc_lander.py').read())"
  ```
- Four coloured 10 cm cubes (red, green, blue, grey) are dropped at random
  spots on the sand pit every launch, at least 3.2 m from the lander and 2 m from
  the rover. The spots are printed as `[gazebo.launch] cube <colour>: ...`, and
  `cube_seed:=<n>` repeats a layout.
- A blue sky with clouds (Gazebo's built-in skybox) and a visible sun, which
  also casts the scene's shadows.
- A fence of sponsor banners (Caterpillar, ELO2, ARC, Boeing, ispace) stands on
  the outer ground, about 3–6 m out from the sand pit, on the south, east and
  west sides (x -16..20.7, y -9..27.75).
- The north (long) side has no banners. Instead there are two small 5-tier
  grandstands in the middle, split by a walkway and facing the pit, with five big
  oak trees behind them. The trees are `models/oak_tree`, the Gazebo Fuel "Oak
  tree" (CC0) at 1.8x scale, copied into the repo so nothing has to download.
- The surface follows the scan's spot heights: the origin is 0, and the other
  marked points are 300, 500 and 680 mm.

Everything is generated by `src/perseus_simulation/tools/generate_arc2026_arena.py`:
the heightmap, the terrain and rock meshes, the textures, and the world file. To
change the arena, edit the tables at the top of that script, then re-run it:

```
python3 src/perseus_simulation/tools/generate_arc2026_arena.py   # needs numpy + Pillow
```

The heightmap is used only for collision. The terrain is drawn as a mesh made from
the same grid, because Gazebo's terrain renderer slows the sim to about 0.04x real
time once the lidar and cameras have to render it. Rocks collide as boxes of
about their own size, because mesh-against-heightmap contacts are just as slow.

### Starting pose

The rover spawns at the fixed pose `initial_pose_x/y/yaw`, which defaults to the
scan origin (0, 0, 0): open, flat sand. `random_start:=true` instead draws a
random position and heading inside the Lunabotics starting zone (X -2.25..0,
Y 0..2.25). That zone comes from the arena world on `feature/lunabotics-arena`,
and the chosen pose is printed as `[gazebo.launch] random start: ...`.

```
ros2 launch perseus_simulation perseus_sim.launch.py \
    initial_pose_x:=5.0 initial_pose_y:=2.0 initial_pose_yaw:=1.5708     # other fixed pose
ros2 launch perseus_simulation perseus_sim.launch.py random_start:=true random_seed:=7
```

`start_margin` (default 0.8 m) keeps a random start that far from the zone's edges.

`spawn_on_lander:=true` puts the rover on the lander deck, facing down the ramp,
ready to drive straight down into the pit. The pose comes from
`config/arc2026_lander_spawn.yaml`, which the arena generator writes, and is
printed as `[gazebo.launch] spawn on lander: ...`.

```
pixi run sim spawn_on_lander:=true
```

## Terminal 2: Control Perseus via keyboard

```
pixi run teleop
```

## Other pixi tasks

| Command | Description |
| --- | --- |
| `pixi run build` | Build the colcon workspace only |
| `pixi run sim` | Build + launch the Gazebo simulation |
| `pixi run teleop` | Drive the rover with the keyboard |
| `pixi run clean` | Remove `build/`, `install/`, and `log/` |
| `pixi shell` | Drop into an activated ROS 2 environment |

## Note on start first time

This applies only to `gz_world:=perseus_arc_world.world`: its rocks are
downloaded from Gazebo Fuel the first time you launch it.

It can take a while to download from the gazebo server and there are
only warnings about missing world files to indicate this process is happening (no clear indication of progress of the download).

Therefore when you first launch, please have an internet connection and let gazebo operate for up to 20 minutes to complete the download. It can be useful to monitor your network connection whilst this is happening (e.g. with btop).
