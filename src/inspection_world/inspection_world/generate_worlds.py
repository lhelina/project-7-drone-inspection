#!/usr/bin/env python3
"""Generate the SDF worlds and models from config/worlds.yaml (Member 1, M1.1).

Run from the repository root after editing worlds.yaml:

    python3 src/inspection_world/inspection_world/generate_worlds.py

It rewrites, inside src/inspection_world/:
    worlds/inspection_world.sdf  worlds/wind_turbine.sdf
    worlds/bridge_pier.sdf       worlds/moved_tags.sdf
    models/inspection_structure/{model.sdf, model.config}
    models/x500_inspection/{model.sdf, model.config}

AprilTags are built from geometry (a white plate plus black rectangles),
not from image textures, so they cannot be mirrored or blurred by texture
mapping. The 36h11 bit patterns come from OpenCV, which uses the same codes as
the AprilTag library (pupil-apriltags).
"""
import argparse
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
from inspection_world import world_spec  # noqa: E402

PKG_SRC = os.path.dirname(HERE)

WHITE = ("1 1 1 1", "1 1 1 1", "0.35 0.35 0.35 1")       # ambient, diffuse, emissive
BLACK = ("0.02 0.02 0.02 1", "0.02 0.02 0.02 1", "0 0 0 1")
CONCRETE = ("0.55 0.55 0.53 1", "0.62 0.62 0.6 1", "0 0 0 1")
TOWER = ("0.75 0.76 0.78 1", "0.82 0.83 0.85 1", "0 0 0 1")


# --------------------------------------------------------------------------
# AprilTag bits
# --------------------------------------------------------------------------
def tag_bits(tag_id):
    """8x8 array, 1 = black, row 0 at the top, column 0 at the viewer's left.

    This is the 36h11 tag with its black border, without the white margin.
    """
    import cv2
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    if hasattr(cv2.aruco, "generateImageMarker"):      # OpenCV >= 4.7
        img = cv2.aruco.generateImageMarker(d, tag_id, 8, borderBits=1)
    else:                                              # OpenCV 4.6
        img = cv2.aruco.drawMarker(d, tag_id, 8, borderBits=1)
    return (img < 128).astype(int)


def black_rectangles(bits):
    """Cover the black cells with few rectangles: (row0, col0, rows, cols)."""
    todo = bits.copy()
    rects = []
    n = bits.shape[0]
    for i in range(n):
        j = 0
        while j < n:
            if not todo[i, j]:
                j += 1
                continue
            j1 = j
            while j1 + 1 < n and todo[i, j1 + 1]:
                j1 += 1
            i1 = i
            while i1 + 1 < n and all(todo[i1 + 1, j:j1 + 1]):
                i1 += 1
            todo[i:i1 + 1, j:j1 + 1] = 0
            rects.append((i, j, i1 - i + 1, j1 - j + 1))
            j = j1 + 1
    return rects


# --------------------------------------------------------------------------
# SDF snippets
# --------------------------------------------------------------------------
def fmt(*v):
    return " ".join(f"{x:.4f}".rstrip("0").rstrip(".") if isinstance(x, float) else str(x)
                    for x in v)


def material(colours):
    a, d, e = colours
    return (f"<material><ambient>{a}</ambient><diffuse>{d}</diffuse>"
            f"<specular>0.05 0.05 0.05 1</specular><emissive>{e}</emissive></material>")


def box_visual(name, pos, yaw, size, colours):
    return (f"      <visual name=\"{name}\">\n"
            f"        <pose>{fmt(*[float(p) for p in pos], 0.0, 0.0, float(yaw))}</pose>\n"
            f"        <geometry><box><size>{fmt(*[float(s) for s in size])}</size></box></geometry>\n"
            f"        {material(colours)}\n"
            f"        <cast_shadows>false</cast_shadows>\n"
            f"      </visual>\n")


def tag_visuals(point, tag_size):
    """White plate (10 x 10 cells) with the black 36h11 pattern on top."""
    n = point["normal"]
    right = np.cross([0.0, 0.0, 1.0], n)
    up = np.array([0.0, 0.0, 1.0])
    yaw = math.atan2(n[1], n[0])
    cell = tag_size / 8.0
    plate_t, ink_t = 0.02, 0.004
    tid = point["id"]
    out = [f"      <!-- AprilTag 36h11 id {tid} -->\n",
           box_visual(f"tag_{tid}_plate", point["centre"] + n * plate_t / 2, yaw,
                      (plate_t, 10 * cell, 10 * cell), WHITE)]
    for k, (i, j, rows, cols) in enumerate(black_rectangles(tag_bits(tid))):
        u = (j + (cols - 1) / 2 - 3.5) * cell
        v = (3.5 - (i + (rows - 1) / 2)) * cell
        pos = point["centre"] + n * (plate_t + ink_t / 2) + right * u + up * v
        out.append(box_visual(f"tag_{tid}_ink_{k}", pos, yaw,
                              (ink_t, cols * cell, rows * cell), BLACK))
    return "".join(out)


def structure_model(cfg, world, model_name):
    s = world["structure"]
    h = s["height"]
    if s["type"] == "cylinder":
        geom = f"<cylinder><radius>{s['radius']}</radius><length>{h}</length></cylinder>"
        colours = TOWER
    else:
        geom = f"<box><size>{fmt(float(s['size_x']), float(s['size_y']), float(h))}</size></box>"
        colours = CONCRETE
    tags = "".join(tag_visuals(p, cfg["common"]["tag_size"])
                   for p in world_spec.tag_points(cfg, world))
    return f"""  <model name="{model_name}">
    <static>true</static>
    <link name="structure">
      <collision name="body_collision">
        <pose>0 0 {h / 2} 0 0 0</pose>
        <geometry>{geom}</geometry>
      </collision>
      <visual name="body_visual">
        <pose>0 0 {h / 2} 0 0 0</pose>
        <geometry>{geom}</geometry>
        {material(colours)}
      </visual>
{tags}    </link>
  </model>
"""


WORLD_HEADER = """<?xml version="1.0"?>
<!-- GENERATED by inspection_world/generate_worlds.py from config/worlds.yaml.
     Edit the YAML and regenerate instead of editing this file. -->
<sdf version="1.9">
  <world name="{name}">
    <!-- {description} -->
    <physics name="4ms" type="ignored">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <gravity>0 0 -9.81</gravity>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <!-- Wind: wind_disturbance.py pushes the X500 through this system -->
    <plugin filename="gz-sim-apply-link-wrench-system" name="gz::sim::systems::ApplyLinkWrench"/>

    <scene>
      <ambient>0.6 0.6 0.6 1</ambient>
      <background>0.72 0.82 0.95 1</background>
      <shadows>true</shadows>
      <grid>false</grid>
    </scene>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 60 0 0 0</pose>
      <diffuse>0.85 0.85 0.85 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.4 0.3 -0.85</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>150 150</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>150 150</size></plane></geometry>
          <material><ambient>0.42 0.5 0.38 1</ambient><diffuse>0.42 0.5 0.38 1</diffuse>
            <specular>0.05 0.05 0.05 1</specular></material>
        </visual>
      </link>
    </model>

"""

DRONE_INCLUDE = """    <!-- Holybro X500 (official PX4 airframe) with the front camera -->
    <include>
      <uri>model://x500_inspection</uri>
      <name>{name}</name>
      <pose>{pose}</pose>
    </include>
"""


def world_sdf(cfg, world_name):
    world = cfg["worlds"][world_name]
    out = WORLD_HEADER.format(name=world_name, description=world["description"])
    if world.get("structure_model"):
        out += (f"    <include>\n      <uri>model://{world['structure_model']}</uri>\n"
                f"      <name>structure</name>\n      <pose>0 0 0 0 0 0</pose>\n"
                f"    </include>\n\n")
    else:
        out += structure_model(cfg, world, "structure") + "\n"
    spawn, yaw = world_spec.spawn_pose(cfg)
    out += DRONE_INCLUDE.format(name=cfg["common"]["drone"]["model_name"],
                                pose=fmt(*[float(v) for v in spawn], 0.0, 0.0, round(yaw, 4)))
    return out + "  </world>\n</sdf>\n"


MODEL_CONFIG = """<?xml version="1.0"?>
<model>
  <name>{name}</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <author><name>Project 7 drone inspection team</name></author>
  <description>{description}</description>
</model>
"""

# Official X500 motor parameters, copied from PX4-gazebo-models/models/x500.
# We include x500_base (airframe, meshes, IMU) and add these plugins ourselves
# because the PX4 x500 model also loads MotorFailurePlugin, which only exists
# inside PX4 SITL and fails to load without it.
MOTOR = """    <plugin filename="gz-sim-multicopter-motor-model-system"
            name="gz::sim::systems::MulticopterMotorModel">
      <jointName>rotor_{i}_joint</jointName>
      <linkName>rotor_{i}</linkName>
      <turningDirection>{direction}</turningDirection>
      <timeConstantUp>0.0125</timeConstantUp>
      <timeConstantDown>0.025</timeConstantDown>
      <maxRotVelocity>1000.0</maxRotVelocity>
      <motorConstant>8.54858e-06</motorConstant>
      <momentConstant>0.016</momentConstant>
      <commandSubTopic>command/motor_speed</commandSubTopic>
      <motorNumber>{i}</motorNumber>
      <rotorDragCoefficient>8.06428e-05</rotorDragCoefficient>
      <rollingMomentCoefficient>1e-06</rollingMomentCoefficient>
      <rotorVelocitySlowdownSim>10</rotorVelocitySlowdownSim>
      <motorType>velocity</motorType>
    </plugin>
"""


def drone_model(cfg):
    c = cfg["common"]
    cam = c["camera"]
    ox, oy, oz = c["camera_offset"]
    motors = "".join(MOTOR.format(i=i, direction=d)
                     for i, d in enumerate(["ccw", "ccw", "cw", "cw"]))
    return f"""<?xml version="1.0"?>
<!-- GENERATED by inspection_world/generate_worlds.py. -->
<sdf version="1.9">
  <model name="x500_inspection">
    <!-- Official Holybro X500 airframe: base_link (2.0 kg), 4 rotors, IMU.
         Comes from PX4-gazebo-models (BSD-3); found through GZ_SIM_RESOURCE_PATH.
         The zero pose puts base_link at this model's origin, so /odom is base_link. -->
    <include merge="true">
      <uri>model://x500_base</uri>
      <pose>0 0 0 0 0 0</pose>
    </include>

    <!-- Fixed front RGB camera on the nose, looking horizontally forward.
         Image frame_id is camera_optical_frame (+z forward, +x right, +y down). -->
    <link name="camera_link">
      <pose relative_to="base_link">{ox} {oy} {oz} 0 0 0</pose>
      <inertial>
        <mass>0.05</mass>
        <inertia><ixx>4e-05</ixx><iyy>4e-05</iyy><izz>4e-05</izz>
          <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
      </inertial>
      <visual name="camera_housing">
        <pose>-0.02 0 0 0 0 0</pose>
        <geometry><box><size>0.03 0.05 0.04</size></box></geometry>
        <material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material>
      </visual>
      <sensor name="front_camera" type="camera">
        <gz_frame_id>camera_optical_frame</gz_frame_id>
        <topic>camera/image_raw</topic>
        <camera>
          <horizontal_fov>{cam['horizontal_fov']}</horizontal_fov>
          <image>
            <width>{cam['width']}</width>
            <height>{cam['height']}</height>
            <format>R8G8B8</format>
          </image>
          <clip><near>0.05</near><far>300</far></clip>
        </camera>
        <always_on>1</always_on>
        <update_rate>{cam['rate']}</update_rate>
        <visualize>true</visualize>
      </sensor>
    </link>
    <joint name="camera_joint" type="fixed">
      <parent>base_link</parent>
      <child>camera_link</child>
    </joint>

    <!-- Motors: command with actuator_msgs/Actuators.velocity [rad/s] on
         /<model name>/command/motor_speed. Rotor layout (base_link, FLU):
         0 front-right ccw, 1 back-left ccw, 2 front-left cw, 3 back-right cw. -->
{motors}
    <!-- Ground-truth odometry on /model/<model name>/odometry -->
    <plugin filename="gz-sim-odometry-publisher-system"
            name="gz::sim::systems::OdometryPublisher">
      <odom_frame>world</odom_frame>
      <robot_base_frame>base_link</robot_base_frame>
      <odom_publish_frequency>100</odom_publish_frequency>
      <dimensions>3</dimensions>
    </plugin>
  </model>
</sdf>
"""


def write(path, text):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", newline="\n") as f:
        f.write(text)
    print("wrote", os.path.relpath(path, PKG_SRC))


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", default=PKG_SRC, help="inspection_world source folder")
    args = ap.parse_args()
    cfg = world_spec.load_config(os.path.join(args.out, "config", "worlds.yaml"))

    tower_world = next(w for w in cfg["worlds"].values()
                       if w.get("structure_model") == "inspection_structure")
    write(os.path.join(args.out, "models", "inspection_structure", "model.sdf"),
          "<?xml version=\"1.0\"?>\n<!-- GENERATED by generate_worlds.py from "
          "config/worlds.yaml. -->\n<sdf version=\"1.9\">\n"
          + structure_model(cfg, tower_world, "inspection_structure") + "</sdf>\n")
    write(os.path.join(args.out, "models", "inspection_structure", "model.config"),
          MODEL_CONFIG.format(name="inspection_structure",
                              description="Wind turbine tower, radius 2 m, height 20 m, "
                                          "with 6 AprilTag 36h11 inspection points."))
    write(os.path.join(args.out, "models", "x500_inspection", "model.sdf"), drone_model(cfg))
    write(os.path.join(args.out, "models", "x500_inspection", "model.config"),
          MODEL_CONFIG.format(name="x500_inspection",
                              description="Official Holybro X500 (PX4 x500_base) with "
                                          "motor models, front RGB camera and odometry."))
    for name in cfg["worlds"]:
        write(os.path.join(args.out, "worlds", f"{name}.sdf"), world_sdf(cfg, name))


if __name__ == "__main__":
    main()
