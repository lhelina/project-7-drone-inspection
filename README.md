# Project 7: Quadrotor inspection flight

A Holybro X500 in Gazebo Harmonic flies around a structure, hovers in front of
each AprilTag (36h11), centres it in its front camera and records it, without
ever coming closer than **3.0 m** to the structure. We compare our full system
(PID attitude + PID position + Bezier path + visual centring) with a
**proportional-only baseline on straight lines**.

Stack: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic through `ros_gz_sim` and
`ros_gz_bridge`, Python (`rclpy`), no PX4 SITL. World frame ENU, body frame
FLU, camera frame ROS optical, SI units.

| Member | Task | Main files |
|---|---|---|
| 1 | Worlds, baseline, evaluation | `src/inspection_world/`, `launch/baseline.launch.py`, `scripts/`, `bags/`, `results/` |
| 2 | Attitude PID + 4-rotor mixer | `src/attitude_control/`, `tests/test_attitude_control.py` |
| 3 | Position PID | `src/position_control/`, `tests/test_position_control.py` |
| 4 | Bezier path + Foxglove | `src/flight_path/`, `launch/foxglove.launch.py`, `foxglove/` |
| 5 | AprilTag detection + inspection FSM | `src/inspection/`, `tests/test_inspection.py` |

## 1. One-time setup (Ubuntu 24.04 or WSL Ubuntu 24.04)

```bash
# ROS 2 Jazzy desktop: https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz python3-colcon-common-extensions \
                 python3-numpy python3-yaml python3-opencv python3-matplotlib
pip install --user --break-system-packages pupil-apriltags     # optional, OpenCV works too

# official X500 model (PX4-gazebo-models, BSD-3), found by our launch files
git clone --depth 1 https://github.com/PX4/PX4-gazebo-models.git ~/PX4-gazebo-models
```

`ros-jazzy-ros-gz` installs Gazebo Harmonic too. Put the models elsewhere if
you like and `export PX4_GZ_MODELS=/path/to/PX4-gazebo-models/models`.

## 2. Build

```bash
cd ~/project-7-drone-inspection
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash          # in every new terminal
```

## 3. Run (Task 1)

```bash
# baseline flight + scoring in one go (headless; add gui:=true to watch)
ros2 launch launch/baseline.launch.py world:=inspection_world
ros2 launch launch/baseline.launch.py world:=bridge_pier gui:=true

# all four test scenarios, then the plots
python3 scripts/run_evaluation.py campaign --label baseline

# simulation only, to develop your own node against it
python3 scripts/run_simulation.py --world inspection_world [--gui] [--wind]
```

Results land in `results/metrics.csv`, `results/logs/<run_id>/` and
`results/plots/`. See [bags/README.md](bags/README.md) for recording.

## 4. Worlds and test scenarios

All tag positions live in one file,
[src/inspection_world/config/worlds.yaml](src/inspection_world/config/worlds.yaml).
The SDF worlds are generated from it, so do not edit the `.sdf` files by hand:

```bash
python3 src/inspection_world/inspection_world/generate_worlds.py   # after editing worlds.yaml
```

| Scenario | World file | What it tests |
|---|---|---|
| `dev` | `inspection_world.sdf` | development: wind turbine tower, r = 2 m, h = 20 m, tags 0-5 at 4-16 m, 60 deg apart |
| `wind` | `wind_turbine.sdf` | same tower with gusty wind (4 m/s mean towards north, 2 m/s gusts, via ApplyLinkWrench) |
| `pier` | `bridge_pier.sdf` | unseen structure: 4 m x 2 m x 18 m concrete pier, tags 10-15 on the flat faces |
| `moved` | `moved_tags.sdf` | same tower, every tag at a new angle and height |

`models/inspection_structure` is the tower with its tags.
`models/x500_inspection` is the official PX4 `x500_base` airframe with the
official motor parameters, a fixed front camera and ground-truth odometry. We
do not include PX4's `x500` model directly, because it loads a PX4-only plugin.

Tags are 1.0 m black squares (1.25 m with the white margin). The drone spawns
on the ground at (8, 0) facing west (-x).

## 5. Simulation interface (for every node)

Start every node with `use_sim_time:=true`.

| Topic | Type | Notes |
|---|---|---|
| `/clock` | `rosgraph_msgs/Clock` | simulation time |
| `/odom` | `nav_msgs/Odometry` | ground truth at 100 Hz, `world` -> `base_link`; **twist is in the body frame** |
| `/imu` | `sensor_msgs/Imu` | 250 Hz, base_link (FLU) |
| `/camera/image_raw` | `sensor_msgs/Image` | 640x480 rgb8, about 10-15 Hz, `camera_optical_frame` |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | fx = fy = 467.7 px, cx = 320, cy = 240 |
| `/x500/command/motor_speed` | `actuator_msgs/Actuators` | **you publish** `velocity[4]` in rad/s (0-1000) |
| `/tf`, `/tf_static` | | `world` -> `base_link` -> `camera_link` -> `camera_optical_frame` |
| `/wind/velocity`, `/wind/force` | `geometry_msgs/Vector3Stamped` | world frame, only when wind is on |

X500 facts for the controllers: mass 2.114 kg (2.0 airframe + 4 x 0.016 rotors
+ 0.05 camera), inertia diag(0.0217, 0.0217, 0.040) kg m^2, thrust per rotor
`8.54858e-6 * w^2` N, yaw moment `0.016 * thrust` N m. Rotors in base_link:
0 front-right (0.174, -0.174) ccw, 1 back-left (-0.174, 0.174) ccw,
2 front-left (0.174, 0.174) cw, 3 back-right (-0.174, -0.174) cw. The camera
sits 0.20 m forward and 0.06 m below base_link, so the centre of mass is
slightly forward: an integral term is needed to hold position exactly.

The camera is 0.06 m below base_link, so each standoff point is 4.0 m out
from the tag along the surface normal and 0.06 m **above** the tag centre.
Get them in code instead of copying numbers:

```python
from inspection_world import world_spec
cfg = world_spec.load_config()
for p in world_spec.tag_points(cfg, "inspection_world"):   # or "pier", "moved", ...
    print(p["id"], p["standoff"], p["yaw"])                 # metres, radians (ENU)
```

## 6. What the evaluator needs from the full system

`scripts/run_evaluation.py` scores the baseline and our system with the same
rules (see the docstring at the top of the file). For our system it needs:

1. `launch/inspection.launch.py` includes `inspection_world`'s `sim.launch.py`
   and accepts `world:=` and `wind:=`. Then this runs every test:
   `python3 scripts/run_evaluation.py campaign --launch launch/inspection.launch.py --label full`
2. the position controller publishes its current setpoint on `/reference`
   (`geometry_msgs/PoseStamped`, frame `world`), for the tracking error
3. the inspection manager publishes `std_msgs/Bool` `true` on
   `/mission_complete` when it has finished (otherwise the flight time ends
   at the last capture)

A tag counts as captured when, for 1.5 s in a row, its id is detected, its
centre is within +-40 px of the image centre on both axes, base_link is within
0.25 m of its standoff point, and the clearance is at least 3.0 m.

## 7. Baseline results

Proportional-only control on straight lines, run with
`python3 scripts/run_evaluation.py campaign --label baseline` (WSL Ubuntu
24.04, real-time factor about 0.76). Full rows in
[results/metrics.csv](results/metrics.csv), one figure per run in
[results/plots/](results/plots/).

| Scenario | Tags captured | RMS tracking error | Min clearance | Time inside 3 m | Flight time |
|---|---|---|---|---|---|
| dev | 6/6 | 0.73 m | 2.99 m | 3.7 s | 91 s |
| wind | **1/6** | 0.89 m | 2.58 m | 7.4 s | 91 s |
| pier | 6/6 | 0.71 m | **1.92 m** | 20.1 s | 88 s |
| moved | 6/6 | 0.74 m | 2.85 m | 4.9 s | 103 s |

What the full system has to beat:
- **Safety:** every baseline run breaks the 3 m rule. The straight lines cut
  the corners, worst at the pier (1.9 m), which is what the Bezier planner fixes.
- **Wind:** with no integral term the drone sits about 0.35 m downwind of each
  standoff point (0.355 m predicted, 0.346 m measured), outside the 0.25 m
  tolerance, so only 1 of 6 tags is captured.
- **Tracking:** with no feed-forward the drone lags about 1 m behind a
  reference moving at 1 m/s.
- Even in calm air the P-only hover sits 0.20 m off (the camera moves the
  centre of mass forward). That is just inside the 0.25 m tolerance.

![comparison](results/plots/comparison.png)
