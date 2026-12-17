"""Gusty wind on the X500 through Gazebo's ApplyLinkWrench system.

Wind velocity (world frame, ENU):
    v_wind(t) = mean_speed * d + gusts(t)
where d is the wind direction and gusts(t) is a sum of three sine waves with
random phases (fixed seed, so every run gets the same wind).

Force on base_link (quadratic drag on the air speed the drone feels):
    F = 0.5 * rho * CdA * |v_wind - v_drone| * (v_wind - v_drone)

How the force gets into Gazebo (ApplyLinkWrench, measured behaviour):
  * persistent wrenches on the same link ADD UP, and stay until cleared
  * a clear that arrives with a new wrench removes both: "clear then set"
    in one go applies no force at all (that was tested and it fails)
So every 1/rate seconds the node sends only the change since the last
update (the persistent wrenches then sum to the wanted force). Once a second
it consolidates: clear, then 20 ms (sim time, ~5 physics steps) later the
full force, so the list of wrenches inside Gazebo stays short.

Publishes for logging and Foxglove:
    /wind/velocity  geometry_msgs/Vector3Stamped  wind velocity, world frame
    /wind/force     geometry_msgs/Vector3Stamped  force on the drone, world frame
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Vector3Stamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from ros_gz_interfaces.msg import Entity, EntityWrench

from inspection_world import world_spec


def quat_to_rot(w, x, y, z):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def odom_velocity_world(msg):
    """Linear velocity in the world frame.

    Gazebo's OdometryPublisher (bridged to /odom) reports the twist in the
    body frame (child_frame_id = base_link), as nav_msgs/Odometry specifies.
    """
    o = msg.pose.pose.orientation
    v = msg.twist.twist.linear
    return quat_to_rot(o.w, o.x, o.y, o.z) @ np.array([v.x, v.y, v.z])


class WindModel:
    def __init__(self, mean_speed, direction_deg, gust_amplitude, gust_period, seed):
        a = math.radians(direction_deg)
        self.along = np.array([math.cos(a), math.sin(a), 0.0])
        self.across = np.array([-math.sin(a), math.cos(a), 0.0])
        self.mean = mean_speed
        rng = np.random.default_rng(seed)
        self.periods = gust_period * np.array([1.0, 0.43, 0.19])
        self.weights = gust_amplitude * np.array([0.6, 0.3, 0.1])
        self.phase_along = rng.uniform(0, 2 * math.pi, 3)
        self.phase_across = rng.uniform(0, 2 * math.pi, 3)

    def velocity(self, t):
        w = 2 * math.pi / self.periods
        g_along = float(np.sum(self.weights * np.sin(w * t + self.phase_along)))
        g_across = 0.5 * float(np.sum(self.weights * np.sin(w * t + self.phase_across)))
        return (self.mean + g_along) * self.along + g_across * self.across


def drag_force(v_wind, v_drone, rho, drag_area):
    rel = np.asarray(v_wind) - np.asarray(v_drone)
    return 0.5 * rho * drag_area * np.linalg.norm(rel) * rel


class WindNode(Node):
    def __init__(self):
        super().__init__("wind_disturbance")
        cfg = world_spec.load_config()["common"]
        w = cfg["wind"]
        self.declare_parameter("mean_speed", float(w["mean_speed"]))
        self.declare_parameter("direction_deg", float(w["direction_deg"]))
        self.declare_parameter("gust_amplitude", float(w["gust_amplitude"]))
        self.declare_parameter("gust_period", float(w["gust_period"]))
        self.declare_parameter("drag_area", float(w["drag_area"]))
        self.declare_parameter("air_density", float(w["air_density"]))
        self.declare_parameter("seed", int(w["seed"]))
        self.declare_parameter("rate", 20.0)
        self.declare_parameter("link", cfg["drone"]["model_name"] + "::base_link")
        p = lambda n: self.get_parameter(n).value  # noqa: E731

        self.model = WindModel(p("mean_speed"), p("direction_deg"), p("gust_amplitude"),
                               p("gust_period"), p("seed"))
        self.rho, self.cda = p("air_density"), p("drag_area")
        self.entity = Entity(name=p("link"), type=Entity.LINK)
        self.v_drone = None
        self.applied = np.zeros(3)      # sum of the persistent wrenches in Gazebo
        self.force = np.zeros(3)        # force we want right now
        self.ticks = 0
        self.consolidate_every = max(int(round(p("rate"))), 1)
        self.refill_timer = None

        self.pub_wrench = self.create_publisher(EntityWrench, "/wind/wrench_persistent", 10)
        self.pub_clear = self.create_publisher(Entity, "/wind/wrench_clear", 10)
        self.pub_vel = self.create_publisher(Vector3Stamped, "/wind/velocity", 10)
        self.pub_force = self.create_publisher(Vector3Stamped, "/wind/force", 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.create_timer(1.0 / p("rate"), self.update)
        self.get_logger().info(
            f"wind {p('mean_speed'):.1f} m/s towards {p('direction_deg'):.0f} deg, "
            f"gusts {p('gust_amplitude'):.1f} m/s, on {p('link')}")

    def on_odom(self, msg):
        self.v_drone = odom_velocity_world(msg)

    def update(self):
        if self.v_drone is None:        # drone not spawned yet
            return
        now = self.get_clock().now()
        t = now.nanoseconds * 1e-9
        v_wind = self.model.velocity(t)
        self.force = drag_force(v_wind, self.v_drone, self.rho, self.cda)

        if self.refill_timer is None:            # not in the middle of a clear
            self.ticks += 1
            if self.ticks % self.consolidate_every == 0:
                self.pub_clear.publish(self.entity)
                self.applied = np.zeros(3)
                self.refill_timer = self.create_timer(0.02, self.refill)
            else:
                self.send(self.force - self.applied)
                self.applied = self.force.copy()

        for pub, vec in ((self.pub_vel, v_wind), (self.pub_force, self.force)):
            out = Vector3Stamped()
            out.header.stamp = now.to_msg()
            out.header.frame_id = "world"
            out.vector.x, out.vector.y, out.vector.z = map(float, vec)
            pub.publish(out)

    def refill(self):
        """Second half of a consolidation: the full force, once the clear is done."""
        self.refill_timer.cancel()
        self.destroy_timer(self.refill_timer)
        self.refill_timer = None
        self.send(self.force)
        self.applied = self.force.copy()

    def send(self, force):
        msg = EntityWrench()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "world"
        msg.entity = self.entity
        msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z = map(float, force)
        self.pub_wrench.publish(msg)


def main():
    rclpy.init()
    node = WindNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            # leave no wind behind if the simulation keeps running
            node.pub_clear.publish(node.entity)
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
