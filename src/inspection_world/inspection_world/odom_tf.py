"""Broadcast the drone's TF tree from the simulator's ground-truth odometry.

    world -> base_link                      (dynamic, from /odom)
    base_link -> camera_link                (static, camera_offset in worlds.yaml)
    camera_link -> camera_optical_frame     (static, ROS optical convention)
"""
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from inspection_world import world_spec


class OdomTf(Node):
    def __init__(self):
        super().__init__("odom_tf")
        cfg = world_spec.load_config()
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)

        ox, oy, oz = cfg["common"]["camera_offset"]
        cam = self._transform("base_link", "camera_link", (ox, oy, oz), (0.0, 0.0, 0.0, 1.0))
        # optical: +z forward (= link +x), +x right (= link -y), +y down (= link -z)
        optical = self._transform("camera_link", "camera_optical_frame",
                                  (0.0, 0.0, 0.0), (-0.5, 0.5, -0.5, 0.5))
        self.static_tf.sendTransform([cam, optical])
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)

    def _transform(self, parent, child, xyz, xyzw):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = parent
        t.child_frame_id = child
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = xyz
        q = t.transform.rotation
        q.x, q.y, q.z, q.w = xyzw
        return t

    def on_odom(self, msg):
        t = TransformStamped()
        t.header.stamp = msg.header.stamp
        t.header.frame_id = "world"
        t.child_frame_id = "base_link"
        p = msg.pose.pose.position
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = p.x, p.y, p.z
        t.transform.rotation = msg.pose.pose.orientation
        self.tf.sendTransform(t)


def main():
    rclpy.init()
    node = OdomTf()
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
