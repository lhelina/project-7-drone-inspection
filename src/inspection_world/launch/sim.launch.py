"""Start the simulation only: Gazebo Harmonic + ROS-Gazebo bridge + TF + wind.

    ros2 launch inspection_world sim.launch.py world:=inspection_world
    ros2 launch inspection_world sim.launch.py world:=bridge_pier gui:=true
    ros2 launch inspection_world sim.launch.py world:=wind_turbine     (wind on)
    ros2 launch inspection_world sim.launch.py world:=inspection_world wind:=true

'world' takes a world name (inspection_world, wind_turbine, bridge_pier,
moved_tags) or a scenario name (dev, wind, pier, moved).

Teammates: include this file from your own launch file instead of starting
Gazebo yourself, so every node sees the same topics.

ROS topics (see the README for the full table):
    /clock /odom /imu /camera/image_raw /camera/camera_info
    /x500/command/motor_speed (actuator_msgs/Actuators, you publish)
    /wind/velocity /wind/force (when wind is on)
"""
import os
import signal
import subprocess
import tempfile
import time

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = "inspection_world"
DEFAULT_PX4_MODELS = os.environ.get(
    "PX4_GZ_MODELS", os.path.expanduser("~/PX4-gazebo-models/models"))


def truthy(text):
    return str(text).strip().lower() in ("1", "true", "yes", "on")


# --------------------------------------------------------------------------
# Gazebo process clean-up.
# `gz sim` is a ruby wrapper that starts "gz sim server" and "gz sim gui" as
# child processes. When the GUI is slow to close, launch kills only the
# wrapper and the children keep running; the next run then starts a SECOND
# simulator on the same topics and nothing works. So: refuse to start while
# an old Gazebo is alive, and on shutdown stop the whole Gazebo process tree.
# --------------------------------------------------------------------------
def _processes():
    """{pid: (parent pid, command line)} from /proc (Linux)."""
    out = {}
    for d in os.listdir("/proc"):
        if not d.isdigit():
            continue
        try:
            with open(f"/proc/{d}/cmdline", "rb") as f:
                cmd = f.read().replace(b"\0", b" ").decode(errors="replace").strip()
            with open(f"/proc/{d}/stat") as f:
                ppid = int(f.read().rsplit(")", 1)[1].split()[1])
        except (OSError, ValueError, IndexError):
            continue
        out[int(d)] = (ppid, cmd)
    return out


def running_gazebo():
    return sorted(pid for pid, (_, cmd) in _processes().items() if cmd.startswith("gz sim"))


def wait_for_old_gazebo(seconds=15.0):
    deadline = time.time() + seconds
    while running_gazebo() and time.time() < deadline:
        time.sleep(0.5)
    left = running_gazebo()
    if left:
        raise RuntimeError(
            f"Gazebo from an earlier run is still running (pids {left}). "
            "Two simulators on the same topics do not work. Stop it with:\n"
            "    pkill -f 'gz sim'\nthen start again.")


def stop_gazebo_tree(world_file):
    """SIGINT every process started for this world, SIGKILL whatever is left 10 s later."""
    procs = _processes()
    tree = {pid for pid, (_, cmd) in procs.items() if world_file in cmd}
    grew = True
    while grew:
        children = {pid for pid, (ppid, _) in procs.items() if ppid in tree} - tree
        tree |= children
        grew = bool(children)
    tree.discard(os.getpid())
    for pid in tree:
        try:
            os.kill(pid, signal.SIGINT)
        except OSError:
            pass
    if tree:
        pids = " ".join(map(str, sorted(tree)))
        subprocess.Popen(["sh", "-c", f"sleep 10; kill -9 {pids} 2>/dev/null"],
                         start_new_session=True)


def bridge_config(world, model):
    """ros_gz_bridge topics. Gazebo names on the right, ROS names on the left."""
    def entry(ros, gz, ros_type, gz_type, direction):
        return {"ros_topic_name": ros, "gz_topic_name": gz, "ros_type_name": ros_type,
                "gz_type_name": gz_type, "direction": direction}
    imu = f"/world/{world}/model/{model}/link/base_link/sensor/imu_sensor/imu"
    return [
        entry("/clock", "/clock", "rosgraph_msgs/msg/Clock", "gz.msgs.Clock", "GZ_TO_ROS"),
        entry("/odom", f"/model/{model}/odometry", "nav_msgs/msg/Odometry",
              "gz.msgs.Odometry", "GZ_TO_ROS"),
        entry("/imu", imu, "sensor_msgs/msg/Imu", "gz.msgs.IMU", "GZ_TO_ROS"),
        entry("/camera/image_raw", "/camera/image_raw", "sensor_msgs/msg/Image",
              "gz.msgs.Image", "GZ_TO_ROS"),
        entry("/camera/camera_info", "/camera/camera_info", "sensor_msgs/msg/CameraInfo",
              "gz.msgs.CameraInfo", "GZ_TO_ROS"),
        entry(f"/{model}/command/motor_speed", f"/{model}/command/motor_speed",
              "actuator_msgs/msg/Actuators", "gz.msgs.Actuators", "ROS_TO_GZ"),
        entry("/wind/wrench_persistent", f"/world/{world}/wrench/persistent",
              "ros_gz_interfaces/msg/EntityWrench", "gz.msgs.EntityWrench", "ROS_TO_GZ"),
        entry("/wind/wrench_clear", f"/world/{world}/wrench/clear",
              "ros_gz_interfaces/msg/Entity", "gz.msgs.Entity", "ROS_TO_GZ"),
    ]


def setup(context):
    from inspection_world import world_spec
    share = get_package_share_directory(PKG)

    cfg = world_spec.load_config()
    world = world_spec.resolve_world(cfg, LaunchConfiguration("world").perform(context))
    wind_arg = LaunchConfiguration("wind").perform(context)
    wind = cfg["worlds"][world]["wind"] if wind_arg == "auto" else truthy(wind_arg)
    gui = truthy(LaunchConfiguration("gui").perform(context))
    headless = truthy(LaunchConfiguration("headless_rendering").perform(context))
    px4_models = os.path.expanduser(LaunchConfiguration("px4_models").perform(context))
    verbosity = LaunchConfiguration("verbosity").perform(context)
    model = cfg["common"]["drone"]["model_name"]

    if not os.path.isdir(os.path.join(px4_models, "x500_base")):
        raise RuntimeError(
            f"PX4 X500 model not found in '{px4_models}'. Run once:\n"
            "  git clone --depth 1 https://github.com/PX4/PX4-gazebo-models.git "
            "~/PX4-gazebo-models\n"
            "or pass px4_models:=/path/to/PX4-gazebo-models/models")

    resource_path = os.pathsep.join(
        p for p in (os.path.join(share, "models"), px4_models,
                    os.environ.get("GZ_SIM_RESOURCE_PATH", "")) if p)

    world_file = os.path.join(share, "worlds", f"{world}.sdf")
    gz_args = f"-r -v {verbosity} "
    if not gui:
        gz_args += "-s " + ("--headless-rendering " if headless else "")
    gz_args += world_file

    fd, bridge_file = tempfile.mkstemp(prefix="inspection_bridge_", suffix=".yaml")
    with os.fdopen(fd, "w") as f:
        yaml.safe_dump(bridge_config(world, model), f)

    wait_for_old_gazebo()

    actions = [
        LogInfo(msg=f"[inspection_world] world={world} wind={wind} gui={gui}"),
        RegisterEventHandler(OnShutdown(
            on_shutdown=lambda event, ctx: stop_gazebo_tree(world_file))),
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", resource_path),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")),
            launch_arguments={"gz_args": gz_args, "on_exit_shutdown": "true"}.items()),
        Node(package="ros_gz_bridge", executable="parameter_bridge", name="gz_bridge",
             output="log",
             parameters=[{"config_file": bridge_file, "use_sim_time": True}]),
        Node(package=PKG, executable="odom_tf", name="odom_tf", output="log",
             parameters=[{"use_sim_time": True}]),
    ]
    if wind:
        actions.append(Node(package=PKG, executable="wind_disturbance",
                            name="wind_disturbance", output="screen",
                            parameters=[{"use_sim_time": True}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value="inspection_world",
                              description="world or scenario name"),
        DeclareLaunchArgument("wind", default_value="auto",
                              description="auto (world default), true or false"),
        DeclareLaunchArgument("gui", default_value="false",
                              description="open the Gazebo window"),
        DeclareLaunchArgument("headless_rendering", default_value="true",
                              description="render the camera without a display (EGL)"),
        DeclareLaunchArgument("px4_models", default_value=DEFAULT_PX4_MODELS,
                              description="PX4-gazebo-models/models folder"),
        DeclareLaunchArgument("verbosity", default_value="2",
                              description="Gazebo console verbosity 0-4"),
        OpaqueFunction(function=setup),
    ])
