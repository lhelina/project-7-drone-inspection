#!/usr/bin/env python3
"""Start the simulation only, headless by default (Member 1, M1.3).

Gazebo Harmonic + ROS-Gazebo bridge + TF (+ wind), no controller. Use it
while developing your own node, then start your node in another terminal.

    python3 scripts/run_simulation.py                        # dev tower, headless
    python3 scripts/run_simulation.py --world bridge_pier --gui
    python3 scripts/run_simulation.py --world wind_turbine   # gusty wind
    python3 scripts/run_simulation.py --world dev --wind     # wind on any world
    python3 scripts/run_simulation.py --fetch-models         # one-time X500 download
    python3 scripts/run_simulation.py --list

Ctrl+C stops everything.
"""
import argparse
import os
import subprocess
import sys

PX4_MODELS_REPO = "https://github.com/PX4/PX4-gazebo-models.git"
DEFAULT_PX4 = os.environ.get("PX4_GZ_MODELS", os.path.expanduser("~/PX4-gazebo-models/models"))

TOPICS = """
ROS topics once it is up (all nodes: use_sim_time:=true)
  /clock                      rosgraph_msgs/Clock          sim time
  /odom                       nav_msgs/Odometry            ground truth, frame world -> base_link,
                                                           twist in base_link (body) frame
  /imu                        sensor_msgs/Imu              250 Hz, base_link (FLU)
  /camera/image_raw           sensor_msgs/Image            640x480 rgb8, camera_optical_frame
  /camera/camera_info         sensor_msgs/CameraInfo
  /x500/command/motor_speed   actuator_msgs/Actuators      YOU publish: velocity[4] in rad/s
  /tf, /tf_static             world -> base_link -> camera_link -> camera_optical_frame
  /wind/velocity, /wind/force geometry_msgs/Vector3Stamped (when wind is on)
"""


def fetch_models():
    root = os.path.dirname(DEFAULT_PX4)
    if os.path.isdir(os.path.join(DEFAULT_PX4, "x500_base")):
        print(f"X500 model already in {DEFAULT_PX4}")
        return 0
    print(f"cloning {PX4_MODELS_REPO} into {root}")
    return subprocess.call(["git", "clone", "--depth", "1", PX4_MODELS_REPO, root])


def main():
    ap = argparse.ArgumentParser(description="Start the inspection simulation (no controller).")
    ap.add_argument("--world", default="inspection_world", help="world or scenario name")
    wind = ap.add_mutually_exclusive_group()
    wind.add_argument("--wind", dest="wind", action="store_const", const="true",
                      help="force wind on")
    wind.add_argument("--no-wind", dest="wind", action="store_const", const="false",
                      help="force wind off")
    ap.add_argument("--gui", action="store_true", help="open the Gazebo window")
    ap.add_argument("--no-headless-rendering", action="store_true",
                    help="render the camera through the display instead of EGL")
    ap.add_argument("--fetch-models", action="store_true",
                    help="download the official PX4 X500 model and exit")
    ap.add_argument("--list", action="store_true", help="list worlds and scenarios and exit")
    args = ap.parse_args()

    if args.fetch_models:
        return fetch_models()
    if args.list:
        from inspection_world import world_spec
        cfg = world_spec.load_config()
        for name, w in cfg["worlds"].items():
            print(f"  {name:18s} {w['description']}")
        print("scenarios:", ", ".join(f"{k}={v['world']}" for k, v in cfg["scenarios"].items()))
        return 0
    if not os.path.isdir(os.path.join(DEFAULT_PX4, "x500_base")):
        print(f"X500 model not found in {DEFAULT_PX4}.\n"
              "Run once:  python3 scripts/run_simulation.py --fetch-models")
        return 1

    cmd = ["ros2", "launch", "inspection_world", "sim.launch.py",
           f"world:={args.world}", f"wind:={args.wind or 'auto'}",
           f"gui:={'true' if args.gui else 'false'}",
           f"headless_rendering:={'false' if args.no_headless_rendering else 'true'}",
           f"px4_models:={DEFAULT_PX4}"]
    print(" ".join(cmd))
    print(TOPICS)
    print("This starts ONLY the simulator: the drone stays on the ground until a\n"
          "controller runs. To fly the baseline, open a second terminal and run:\n"
          f"    python3 scripts/run_baseline.py --world {args.world}\n")
    try:
        return subprocess.call(cmd)
    except KeyboardInterrupt:
        return 0


if __name__ == "__main__":
    sys.exit(main())
