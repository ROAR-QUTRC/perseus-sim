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
workspace automatically. The lunar moonscape model is also downloaded from the
Gazebo Fuel server the first time you launch — see the note at the bottom.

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
pixi run sim initial_pose_x:=0.0 initial_pose_y:=0.0 initial_pose_yaw:=1.5708
```

The same arguments work with a plain `ros2 launch` from `pixi shell` after
`source install/setup.bash`.

### Launch parameters

| Parameter | Default | Description |
| --- | --- | --- |
| `use_sim_time` | `true` | Use the simulated clock |
| `headless` | `false` | Run only the Gazebo server, no GUI; lidar and cameras still render offscreen |
| `gz_world` | `perseus_arc_world.world` | World file in `perseus_simulation/worlds` (an absolute path also works) |
| `payload` | `bucket` | Payload on the rover; `none` for the bare rover |
| `bucket_controller` | `bucket_trajectory_controller` | `payload:=bucket` only. One of `none`, `bucket_trajectory_controller`, `bucket_lift_controller`, `bucket_tilt_controller`, `bucket_jaw_controller` |
| `skid_slip` | `true` | `false` drops the world's SkidSlip plugin, so the rover turns exactly as commanded |
| `launch_ekf` | `false` | Launch the EKF filter node |
| `initial_pose_x` | `-3.5` | Spawn X (m), used when `random_start:=false` |
| `initial_pose_y` | `-3.0` | Spawn Y (m), used when `random_start:=false` |
| `initial_pose_z` | `0.35` | Spawn Z (m) |
| `initial_pose_yaw` | `0.0` | Spawn yaw (rad), used when `random_start:=false` |
| `random_start` | `false` | Spawn at a random pose inside the Lunabotics starting zone |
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

### Starting pose

The rover spawns at the fixed pose `initial_pose_x/y/yaw` (default -3.5, -3.0,
0.0). `random_start:=true` instead draws a random position and heading inside
the Lunabotics starting zone (X -2.25..0, Y 0..2.25), which is laid out for the
arena world on `feature/lunabotics-arena`; the chosen pose is printed as
`[gazebo.launch] random start: ...`.

```
ros2 launch perseus_simulation perseus_sim.launch.py \
    initial_pose_x:=0.0 initial_pose_y:=0.0 initial_pose_yaw:=1.5708     # other fixed pose
ros2 launch perseus_simulation perseus_sim.launch.py random_start:=true random_seed:=7
```

`start_margin` (default 0.8 m) keeps a random start that far from the zone's edges.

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

The lunar moonscape model is downloaded the first time you launch the simulation.

It can take a while to download from the gazebo server and there are
only warnings about missing world files to indicate this process is happening (no clear indication of progress of the download).

Therefore when you first launch, please have an internet connection and let gazebo operate for up to 20 minutes to complete the download. It can be useful to monitor your network connection whilst this is happening (e.g. with btop).
