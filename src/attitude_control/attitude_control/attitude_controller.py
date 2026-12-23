import math

import numpy as np
import rclpy
from actuator_msgs.msg import Actuators
from drone_interfaces.msg import AttitudeSetpoint, RotorThrusts
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu

from attitude_control.attitude_math import (
    euler_to_matrix,
    mixer,
    orientation_error,
    quat_to_matrix,
)


INERTIA = np.array([0.0217, 0.0217, 0.040])


class RatePid:
    def __init__(self, kp, ki, kd, integral_limit):
        self.kp = np.asarray(kp)
        self.ki = np.asarray(ki)
        self.kd = np.asarray(kd)
        self.integral_limit = np.asarray(integral_limit)
        self.integral = np.zeros(3)
        self.last_error = np.zeros(3)
        self.last_time = None

    def reset(self):
        self.integral[:] = 0.0
        self.last_error[:] = 0.0
        self.last_time = None

    def update(self, error, now):
        dt = 0.01 if self.last_time is None else max(now - self.last_time, 1e-3)
        self.last_time = now
        self.integral += error * dt
        self.integral = np.clip(
            self.integral, -self.integral_limit, self.integral_limit)
        derivative = (error - self.last_error) / dt
        self.last_error = error.copy()
        return self.kp * error + self.ki * self.integral + self.kd * derivative


class AttitudeController(Node):
    def __init__(self):
        super().__init__("attitude_controller")

        self.declare_parameter("kp_attitude", [6.0, 6.0, 3.0])
        self.declare_parameter("kp_rate", [18.0, 18.0, 10.0])
        self.declare_parameter("ki_rate", [2.0, 2.0, 1.0])
        self.declare_parameter("kd_rate", [0.4, 0.4, 0.2])
        self.declare_parameter("integral_limit", [0.5, 0.5, 0.5])
        self.declare_parameter("max_tilt", math.radians(30.0))
        self.declare_parameter("min_thrust", 0.0)
        self.declare_parameter("max_thrust", 21.0)
        self.declare_parameter("motor_model", 8.54858e-6)
        self.declare_parameter("max_motor_speed", 1000.0)

        self.kp_attitude = np.asarray(
            self.get_parameter("kp_attitude").value)
        self.rate_pid = RatePid(
            self.get_parameter("kp_rate").value,
            self.get_parameter("ki_rate").value,
            self.get_parameter("kd_rate").value,
            self.get_parameter("integral_limit").value,
        )
        self.max_tilt = float(self.get_parameter("max_tilt").value)
        self.min_thrust = float(self.get_parameter("min_thrust").value)
        self.max_thrust = float(self.get_parameter("max_thrust").value)
        self.motor_model = float(self.get_parameter("motor_model").value)
        self.max_motor_speed = float(
            self.get_parameter("max_motor_speed").value)

        self.orientation = np.eye(3)
        self.gyro = np.zeros(3)
        self.setpoint = np.array([0.0, 0.0, 0.0])
        self.thrust = 0.0
        self.has_setpoint = False
        self.last_setpoint_time = None
        self.setpoint_timeout = 0.5

        self.motor_pub = self.create_publisher(
            Actuators, "/x500/command/motor_speed", 10)
        self.thrust_pub = self.create_publisher(
            RotorThrusts, "/x500/rotor_thrusts", 10)
        self.create_subscription(
            AttitudeSetpoint, "/attitude_setpoint", self.on_setpoint, 10)
        self.create_subscription(Odometry, "/odom", self.on_odometry, 50)
        self.create_subscription(Imu, "/imu", self.on_imu, 100)
        self.control_timer = self.create_timer(0.004, self.control_step)

    def on_setpoint(self, msg):
        roll = float(np.clip(msg.roll, -self.max_tilt, self.max_tilt))
        pitch = float(np.clip(msg.pitch, -self.max_tilt, self.max_tilt))
        self.setpoint = np.array([roll, pitch, msg.yaw])
        self.thrust = float(np.clip(
            msg.thrust, self.min_thrust, self.max_thrust))
        self.has_setpoint = True
        self.last_setpoint_time = self.get_clock().now().nanoseconds * 1e-9

    def on_odometry(self, msg):
        q = msg.pose.pose.orientation
        self.orientation = quat_to_matrix(q.w, q.x, q.y, q.z)

    def on_imu(self, msg):
        self.gyro = np.array([
            msg.angular_velocity.x,
            msg.angular_velocity.y,
            msg.angular_velocity.z,
        ])

    def control_step(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if not self.has_setpoint or (
                self.last_setpoint_time is not None
                and now - self.last_setpoint_time > self.setpoint_timeout):
            thrust = 0.0
            self.rate_pid.reset()
        else:
            thrust = self.thrust

        desired = euler_to_matrix(*self.setpoint)
        attitude_error = orientation_error(desired, self.orientation)
        desired_rate = -self.kp_attitude * attitude_error
        rate_error = desired_rate - self.gyro
        torque = INERTIA * self.rate_pid.update(rate_error, now)
        rotor_thrusts = mixer(thrust, torque)

        motor_speeds = np.sqrt(np.clip(
            rotor_thrusts / self.motor_model,
            0.0,
            self.max_motor_speed * self.max_motor_speed,
        ))
        motor_speeds = np.minimum(motor_speeds, self.max_motor_speed)

        stamp = self.get_clock().now().to_msg()
        motor_msg = Actuators()
        motor_msg.header.stamp = stamp
        motor_msg.velocity = [float(v) for v in motor_speeds]
        self.motor_pub.publish(motor_msg)

        thrust_msg = RotorThrusts()
        thrust_msg.header.stamp = stamp
        thrust_msg.thrusts = [float(v) for v in rotor_thrusts]
        self.thrust_pub.publish(thrust_msg)


def main(args=None):
    rclpy.init(args=args)
    node = AttitudeController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
