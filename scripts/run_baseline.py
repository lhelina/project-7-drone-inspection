#!/usr/bin/env python3
"""Proportional-only baseline flight (Member 1, M1.3).

This is the reference the team's system is compared against:
  * path: straight lines between the standoff points (no Bezier, no
    clearance check), visiting the tags in the order of worlds.yaml
  * position control: proportional only, cascaded
        v_sp = Kp_pos * (p_ref - p)              (no I, no D, no feed-forward)
        a_sp = Kp_vel * (v_sp - v)
  * attitude control: proportional only, cascaded
        w_sp = -Kp_att * e_R ,  torque = J * Kp_rate * (w_sp - w)
  * 4-rotor X mixer -> motor speeds on /x500/command/motor_speed
  * no visual servoing: the drone faces the tag and waits HOLD seconds

The run_evaluation.py node decides independently whether each tag was
captured (same rules for the baseline and for the full system).

Usage (simulation already running, workspace sourced):
    python3 scripts/run_baseline.py --world inspection_world
Publishes:
    /x500/command/motor_speed  actuator_msgs/Actuators  motor speeds [rad/s]
    /reference                 geometry_msgs/PoseStamped  current setpoint (world)
    /mission_complete          std_msgs/Bool  true once landed
"""
import argparse
import math
import sys

import numpy as np
import rclpy
from actuator_msgs.msg import Actuators
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, String

from inspection_world import world_spec
from inspection_world.wind_disturbance import odom_velocity_world, quat_to_rot

# ---- X500 physical model (PX4-gazebo-models x500_base + our 0.05 kg camera)
G = 9.81
MASS = 2.0 + 4 * 0.016076923 + 0.05            # kg
INERTIA = np.array([0.0217, 0.0217, 0.040])    # kg m^2
K_F = 8.54858e-06                              # N / (rad/s)^2, motorConstant
K_M = 0.016                                    # m, momentConstant
MAX_SPEED = 1000.0                             # rad/s, maxRotVelocity
# rotor (x, y) in base_link and yaw-torque coefficient (ccw rotor -> -K_M)
ROTORS = [(0.174, -0.174, -K_M), (-0.174, 0.174, -K_M),
          (0.174, 0.174, K_M), (-0.174, -0.174, K_M)]
MIX = np.linalg.inv(np.array([[1.0] * 4,
                              [y for _, y, _ in ROTORS],
                              [-x for x, _, _ in ROTORS],
                              [c for _, _, c in ROTORS]]))

# ---- proportional gains (the only gains in the baseline)
KP_POS = np.array([1.0, 1.0, 1.2])     # 1/s
KP_VEL = np.array([2.0, 2.0, 3.0])     # 1/s
KP_ATT = np.array([6.0, 6.0, 3.0])     # 1/s
KP_RATE = np.array([18.0, 18.0, 10.0]) # 1/s
MAX_VEL_XY, MAX_VEL_Z = 2.5, 1.5       # m/s
MAX_ACC_XY = 4.0                       # m/s^2
MAX_TILT = math.radians(30)

# ---- mission
SPEED = 1.0          # m/s along each straight line
YAW_RATE = 0.5       # rad/s, slowest heading change allowed on a segment
HOLD = 5.0           # s at each standoff point
CLIMB = 2.5          # m, take-off height above the spawn point
START_DELAY = 2.0    # s of sim time before take-off


def wrap(a):
    return math.remainder(a, 2 * math.pi)


def build_plan(points, start, start_yaw):
    """List of segments (t0, t1, p0, p1, yaw0, yaw1, label)."""
    top = start + np.array([0.0, 0.0, CLIMB])
    waypoints = [(top, start_yaw, 2.0, "takeoff")]
    for p in points:
        waypoints.append((p["standoff"], p["yaw"], HOLD, f"tag {p['id']}"))
    waypoints.append((top, points[-1]["yaw"], 1.0, "return"))
    waypoints.append((start.copy(), points[-1]["yaw"], 2.0, "land"))

    plan, t, pos, yaw = [], START_DELAY, start.copy(), start_yaw
    for target, target_yaw, hold, label in waypoints:
        target_yaw = yaw + wrap(target_yaw - yaw)
        speed = 0.5 if label == "land" else SPEED
        dur = max(np.linalg.norm(target - pos) / speed,
                  abs(target_yaw - yaw) / YAW_RATE, 1.0)
        plan.append((t, t + dur, pos, target, yaw, target_yaw, f"to {label}"))
        t += dur
        plan.append((t, t + hold, target, target, target_yaw, target_yaw, f"at {label}"))
        t += hold
        pos, yaw = target, target_yaw
    return plan


def reference(plan, t):
    """Setpoint at time t: (position, yaw, phase label, finished)."""
    if t < plan[0][0]:
        return plan[0][2], plan[0][4], "waiting", False
    for t0, t1, p0, p1, y0, y1, label in plan:
        if t < t1:
            f = (t - t0) / (t1 - t0)
            return p0 + f * (p1 - p0), y0 + f * (y1 - y0), label, False
    last = plan[-1]
    return last[3], last[5], "landed", True


def control(p, v, rot, w, p_ref, yaw_ref):
    """P-only cascade. Returns the 4 motor speeds [rad/s]."""
    v_sp = KP_POS * (p_ref - p)
    n = np.linalg.norm(v_sp[:2])
    if n > MAX_VEL_XY:
        v_sp[:2] *= MAX_VEL_XY / n
    v_sp[2] = np.clip(v_sp[2], -MAX_VEL_Z, MAX_VEL_Z)

    a_sp = KP_VEL * (v_sp - v)
    n = np.linalg.norm(a_sp[:2])
    if n > MAX_ACC_XY:
        a_sp[:2] *= MAX_ACC_XY / n
    a_sp[2] = np.clip(a_sp[2], -0.7 * G, 0.6 * G)

    f = MASS * (a_sp + np.array([0.0, 0.0, G]))
    tilt = math.atan2(np.linalg.norm(f[:2]), f[2])
    if tilt > MAX_TILT:
        f[:2] *= math.tan(MAX_TILT) * f[2] / np.linalg.norm(f[:2])
    z_b = f / np.linalg.norm(f)
    y_b = np.cross(z_b, [math.cos(yaw_ref), math.sin(yaw_ref), 0.0])
    y_b /= np.linalg.norm(y_b)
    r_des = np.column_stack([np.cross(y_b, z_b), y_b, z_b])

    e = r_des.T @ rot - rot.T @ r_des
    e_rot = 0.5 * np.array([e[2, 1], e[0, 2], e[1, 0]])
    w_sp = -KP_ATT * e_rot
    torque = INERTIA * KP_RATE * (w_sp - w)
    thrust = float(f @ rot[:, 2])

    t_i = MIX @ np.array([thrust, *torque])
    return np.sqrt(np.clip(t_i, 0.0, None) / K_F).clip(0.0, MAX_SPEED)


class Baseline(Node):
    def __init__(self, world):
        super().__init__("baseline_controller",
                         parameter_overrides=[Parameter("use_sim_time", value=True)])
        cfg = world_spec.load_config()
        self.points = world_spec.tag_points(cfg, world)
        self.model = cfg["common"]["drone"]["model_name"]
        _, self.spawn_yaw = world_spec.spawn_pose(cfg)
        self.plan = None
        self.t0 = None
        self.gyro = np.zeros(3)
        self.done = False
        self.phase = ""

        self.pub_motor = self.create_publisher(
            Actuators, f"/{self.model}/command/motor_speed", 10)
        self.pub_ref = self.create_publisher(PoseStamped, "/reference", 10)
        self.pub_done = self.create_publisher(Bool, "/mission_complete", 10)
        self.pub_phase = self.create_publisher(String, "/baseline/phase", 10)
        self.create_subscription(Imu, "/imu", self.on_imu, 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.get_logger().info(
            f"baseline: {len(self.points)} tags in world '{world_spec.resolve_world(cfg, world)}'")

    def on_imu(self, msg):
        w = msg.angular_velocity
        self.gyro = np.array([w.x, w.y, w.z])

    def on_odom(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p = msg.pose.pose.position
        o = msg.pose.pose.orientation
        pos = np.array([p.x, p.y, p.z])
        if self.plan is None:
            self.t0 = t
            self.plan = build_plan(self.points, pos, self.spawn_yaw)
            total = self.plan[-1][1]
            self.get_logger().info(f"plan ready, {total:.0f} s of flight")
        p_ref, yaw_ref, phase, finished = reference(self.plan, t - self.t0)
        if phase != self.phase:
            self.phase = phase
            self.get_logger().info(f"[{t - self.t0:6.1f} s] {phase}")
            self.pub_phase.publish(String(data=phase))

        if phase == "waiting" or finished:
            speeds = np.zeros(4)
        else:
            speeds = control(pos, odom_velocity_world(msg), quat_to_rot(o.w, o.x, o.y, o.z),
                             self.gyro, p_ref, yaw_ref)
        cmd = Actuators()
        cmd.header.stamp = msg.header.stamp
        cmd.velocity = [float(s) for s in speeds]
        self.pub_motor.publish(cmd)

        if phase != "waiting":
            ref = PoseStamped()
            ref.header.stamp = msg.header.stamp
            ref.header.frame_id = "world"
            ref.pose.position.x, ref.pose.position.y, ref.pose.position.z = map(float, p_ref)
            ref.pose.orientation.z = math.sin(yaw_ref / 2)
            ref.pose.orientation.w = math.cos(yaw_ref / 2)
            self.pub_ref.publish(ref)
        if finished and not self.done:
            self.done = True
            self.get_logger().info("mission complete, motors off")
        self.pub_done.publish(Bool(data=self.done))


def main():
    ap = argparse.ArgumentParser(description="Proportional-only straight-line baseline")
    ap.add_argument("--world", default="inspection_world",
                    help="world or scenario name from worlds.yaml")
    args, ros_args = ap.parse_known_args()
    rclpy.init(args=[sys.argv[0]] + ros_args)
    node = Baseline(args.world)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
