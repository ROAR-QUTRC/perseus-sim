from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    PathJoinSubstitution,
    LaunchConfiguration,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import math
import os
import random
import re
import tempfile

import yaml

from ament_index_python.packages import (
    get_package_prefix,
    get_package_share_directory,
)


# Starting zone in the world frame (guidebook Origin Point at the centre of the
# front wall), as in models/lunabotics_zones.
START_ZONE_X = (-2.25, 0.0)
START_ZONE_Y = (0.0, 2.25)

# Coloured 10 cm cubes (as in the old world), dropped at random spots on the
# ARC 2026 sand pit (x -12.65..17.35, y -3.2..21.95, less CUBE_MARGIN) every
# launch, clear of the lander and the rover's spawn point.
CUBE_COLOURS = {
    "red": "0.7 0 0",
    "green": "0 0.6 0",
    "blue": "0 0 0.7",
    "grey": "0.5 0.5 0.5",
}
CUBE_AREA_X = (-12.65, 17.35)
CUBE_AREA_Y = (-3.2, 21.95)
CUBE_MARGIN = 1.0
CUBE_DROP_Z = 1.8        # above the highest sand, so they fall onto it
CUBE_CLEAR_LANDER = 3.2  # m from the lander centre (deck + ramp)
CUBE_CLEAR_ROVER = 2.0   # m from the rover spawn point
CUBE_SDF = """<sdf version="1.9"><model name="cube_{name}"><pose>0 0 0 0 0 0</pose>
<link name="link"><inertial><mass>0.1</mass><inertia><ixx>0.000167</ixx><iyy>0.000167</iyy>
<izz>0.000167</izz></inertia></inertial>
<collision name="c"><geometry><box><size>0.1 0.1 0.1</size></box></geometry></collision>
<visual name="v"><geometry><box><size>0.1 0.1 0.1</size></box></geometry>
<material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse><specular>0.2 0.2 0.2 1</specular></material>
</visual></link></model></sdf>"""


def generate_launch_description():
    # ARGUMENTS
    gz_world = LaunchConfiguration("gz_world", default="arc2026_world.sdf")
    headless = LaunchConfiguration("headless")
    skid_slip = LaunchConfiguration("skid_slip")

    # CONFIG + DATA FILES
    gz_bridge_params = PathJoinSubstitution(
        [FindPackageShare("perseus_simulation"), "config", "gz_bridge.yaml"]
    )
    gz_world_path = PathJoinSubstitution(
        [FindPackageShare("perseus_simulation"), "worlds", gz_world]
    )

    arguments = [
        DeclareLaunchArgument(
            "gz_world",
            default_value=PathJoinSubstitution(
                [FindPackageShare("perseus_simulation"), "worlds", gz_world]
            ),
            description="The world file from `perseus_simulation` to use",
        ),
        DeclareLaunchArgument(
            "headless",
            default_value="false",
            description=(
                "If true, run only the Gazebo server, with no GUI window. The "
                "lidar and cameras still render, offscreen"
            ),
        ),
        DeclareLaunchArgument(
            "skid_slip",
            default_value="true",
            description=(
                "If false, drop the world's SkidSlip plugin so the rover turns "
                "exactly as its wheels command, with no slip"
            ),
        ),
        # random_start:=true draws a random position and heading inside the
        # Lunabotics starting zone (START_ZONE_X/Y). That box is laid out for the
        # arena world (feature/lunabotics-arena), so this world defaults to the
        # fixed initial_pose_* arguments below.
        DeclareLaunchArgument(
            "random_start",
            default_value="false",
            description=(
                "If true, spawn at a random x, y and yaw inside the starting zone "
                "(ignoring initial_pose_x/y/yaw); if false, use initial_pose_*"
            ),
        ),
        DeclareLaunchArgument(
            "random_seed",
            default_value="-1",
            description="Seed for random_start, to repeat a draw; -1 picks a new one each launch",
        ),
        DeclareLaunchArgument(
            "start_margin",
            default_value="0.8",
            description=(
                "random_start only: how far, in metres, the spawn point stays from "
                "each edge of the starting zone, so the whole rover (about 0.9 x "
                "0.78 m plus the bucket) is inside the zone at any heading"
            ),
        ),
        # Fixed spawn pose, used when random_start is false. Default is the
        # origin of the ARC 2026 scan (open flat sand in arc2026_world.sdf).
        DeclareLaunchArgument(
            "initial_pose_x",
            default_value="0.0",
            description="Initial X position of the robot",
        ),
        DeclareLaunchArgument(
            "initial_pose_y",
            default_value="0.0",
            description="Initial Y position of the robot",
        ),
        DeclareLaunchArgument(
            "initial_pose_z",
            default_value="0.35",
            description="Initial Z position of the robot",
        ),
        DeclareLaunchArgument(
            "initial_pose_yaw",
            default_value="0.0",
            description="Initial yaw of the robot",
        ),
        DeclareLaunchArgument(
            "cube_seed",
            default_value="-1",
            description="Seed for the random cube positions, to repeat a layout; -1 picks new ones each launch",
        ),
        DeclareLaunchArgument(
            "spawn_on_lander",
            default_value="false",
            description=(
                "arc2026_world.sdf only: spawn on the lander deck, facing down "
                "its ramp (pose from config/arc2026_lander_spawn.yaml). "
                "Overrides random_start and initial_pose_*"
            ),
        ),
    ]

    # ENVIRONMENT
    model_path = os.path.join(
        get_package_share_directory("perseus_simulation"), "models"
    )
    # Prepend our models dir to any inherited GZ_SIM_RESOURCE_PATH rather than
    # overwriting it, so meshes provided by other packages (e.g.
    # realsense2_description under the pixi/conda prefix) still resolve.
    existing_resource_path = os.environ.get("GZ_SIM_RESOURCE_PATH", "")
    resource_path = os.pathsep.join(
        p for p in (model_path, existing_resource_path) if p
    )
    # Our own gz systems (RegolithDig) install to <prefix>/lib.
    plugin_path = os.pathsep.join(
        p
        for p in (
            os.path.join(get_package_prefix("perseus_simulation"), "lib"),
            os.environ.get("GZ_SIM_SYSTEM_PLUGIN_PATH", ""),
        )
        if p
    )
    set_env = [
        SetEnvironmentVariable("PROJ_IGNORE_CELESTIAL_BODY", "YES"),
        # Ensure the model path is set correctly for Gazebo
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", resource_path),
        SetEnvironmentVariable("GZ_SIM_SYSTEM_PLUGIN_PATH", plugin_path),
    ]
    # On a hybrid-graphics laptop GL defaults to the integrated GPU, and this
    # world is rendering-bound (gpu_lidar plus three cameras): on the Intel iGPU
    # it ran at RTF ~0.4, so every sensor published at ~40% of its rate. These
    # ask glvnd for the NVIDIA driver instead (PRIME render offload), for both
    # the GUI (GLX) and --headless-rendering (EGL). Skipped when the NVIDIA
    # driver is absent, where they would leave GL with no vendor at all.
    nvidia_egl_vendor = "/usr/share/glvnd/egl_vendor.d/10_nvidia.json"
    if os.path.exists(nvidia_egl_vendor):
        set_env += [
            SetEnvironmentVariable("__NV_PRIME_RENDER_OFFLOAD", "1"),
            SetEnvironmentVariable("__GLX_VENDOR_LIBRARY_NAME", "nvidia"),
            SetEnvironmentVariable("__EGL_VENDOR_LIBRARY_FILENAMES", nvidia_egl_vendor),
        ]

    # IMPORTED LAUNCH FILES
    def gz_launch(context):
        # Perform the world path substitution
        performed_gz_world_path = gz_world_path.perform(context)
        # Without slip, load a copy of the world with the SkidSlip plugin cut
        # out. The world finds its models by model:// URI, so the copy can
        # live anywhere.
        if not IfCondition(skid_slip).evaluate(context):
            with open(performed_gz_world_path) as f:
                world = f.read()
            world, removed = re.subn(
                r'<plugin\b[^>]*filename="SkidSlip"[^>]*>.*?</plugin>',
                "",
                world,
                flags=re.S,
            )
            if removed:
                with tempfile.NamedTemporaryFile(
                    "w", suffix=".world", delete=False
                ) as f:
                    f.write(world)
                performed_gz_world_path = f.name
        # -s runs the server alone. The gpu_lidar and cameras still need a
        # renderer, which --headless-rendering gives them without a display.
        server_only = (
            "-s --headless-rendering "
            if IfCondition(headless).evaluate(context)
            else ""
        )

        gz_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [
                    PathJoinSubstitution(
                        [
                            FindPackageShare("ros_gz_sim"),
                            "launch",
                            "gz_sim.launch.py",
                        ]
                    )
                ]
            ),
            launch_arguments={
                "gz_args": f"{server_only}-r -v 4 {performed_gz_world_path}",
            }.items(),
        )

        return [gz_launch]

    launch_files = [
        OpaqueFunction(function=gz_launch),
    ]

    # NODES
    gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        parameters=[{"config_file": gz_bridge_params}],
        output="both",
    )

    lander_file = os.path.join(
        get_package_share_directory("perseus_simulation"),
        "config",
        "arc2026_lander_spawn.yaml",
    )

    def cube_nodes(context, rover_xy):
        seed = int(LaunchConfiguration("cube_seed").perform(context))
        rng = random.Random(None if seed < 0 else seed)
        with open(lander_file) as f:
            lander = yaml.safe_load(f)
        keep_out = [
            ((lander["x"], lander["y"]), CUBE_CLEAR_LANDER),
            (rover_xy, CUBE_CLEAR_ROVER),
        ]
        nodes = []
        for name, rgb in CUBE_COLOURS.items():
            while True:
                cx = rng.uniform(CUBE_AREA_X[0] + CUBE_MARGIN, CUBE_AREA_X[1] - CUBE_MARGIN)
                cy = rng.uniform(CUBE_AREA_Y[0] + CUBE_MARGIN, CUBE_AREA_Y[1] - CUBE_MARGIN)
                if all(math.dist((cx, cy), p) > r for p, r in keep_out):
                    break
            print(f"[gazebo.launch] cube {name}: x={cx:.2f} y={cy:.2f}")
            nodes.append(
                Node(
                    package="ros_gz_sim",
                    executable="create",
                    arguments=[
                        "-string", CUBE_SDF.format(name=name, rgb=rgb),
                        "-name", f"cube_{name}",
                        "-x", f"{cx:.3f}",
                        "-y", f"{cy:.3f}",
                        "-z", str(CUBE_DROP_Z),
                        "-Y", f"{rng.uniform(-math.pi, math.pi):.3f}",
                    ],
                    output="both",
                )
            )
        return nodes

    # Spawn the rover on the lander, at a random pose in the starting zone, or
    # at initial_pose_*; then the cubes.
    def spawn(context):
        z = LaunchConfiguration("initial_pose_z").perform(context)
        if IfCondition(LaunchConfiguration("spawn_on_lander")).evaluate(context):
            with open(lander_file) as f:
                pose = yaml.safe_load(f)
            x, y, z, yaw = pose["x"], pose["y"], pose["z"], pose["yaw"]
            print(
                f"[gazebo.launch] spawn on lander: x={x:.3f} y={y:.3f} "
                f"z={z:.3f} yaw={yaw:.3f} rad ({math.degrees(yaw):.0f} deg)"
            )
        elif IfCondition(LaunchConfiguration("random_start")).evaluate(context):
            seed = int(LaunchConfiguration("random_seed").perform(context))
            rng = random.Random(None if seed < 0 else seed)
            margin = float(LaunchConfiguration("start_margin").perform(context))
            x = rng.uniform(START_ZONE_X[0] + margin, START_ZONE_X[1] - margin)
            y = rng.uniform(START_ZONE_Y[0] + margin, START_ZONE_Y[1] - margin)
            yaw = rng.uniform(-math.pi, math.pi)
            print(
                f"[gazebo.launch] random start: x={x:.3f} y={y:.3f} "
                f"yaw={yaw:.3f} rad ({math.degrees(yaw):.0f} deg)"
            )
        else:
            x = LaunchConfiguration("initial_pose_x").perform(context)
            y = LaunchConfiguration("initial_pose_y").perform(context)
            yaw = LaunchConfiguration("initial_pose_yaw").perform(context)
        return [
            Node(
                package="ros_gz_sim",
                executable="create",
                arguments=[
                    "-topic",
                    "robot_description",
                    "-name",
                    "perseus",
                    "-allow_renaming",
                    "true",
                    "-x",
                    str(x),
                    "-y",
                    str(y),
                    "-z",
                    str(z),
                    "-Y",
                    str(yaw),
                ],
                output="both",
            )
        ] + cube_nodes(context, (float(x), float(y)))

    gz_spawn_entity = OpaqueFunction(function=spawn)

    nodes = [
        gz_bridge,
        gz_spawn_entity,
    ]

    return LaunchDescription(set_env + arguments + launch_files + nodes)
