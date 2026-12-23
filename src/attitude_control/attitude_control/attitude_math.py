import math

import numpy as np


K_M = 0.016
ROTORS = [
    (0.174, -0.174, -K_M),
    (-0.174, 0.174, -K_M),
    (0.174, 0.174, K_M),
    (-0.174, -0.174, K_M),
]


def quat_to_matrix(w, x, y, z):
    norm = math.sqrt(w * w + x * x + y * y + z * z)
    if norm == 0.0:
        return np.eye(3)
    w, x, y, z = w / norm, x / norm, y / norm, z / norm
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def euler_to_matrix(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rot_z = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    rot_y = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rot_x = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return rot_z @ rot_y @ rot_x


def orientation_error(desired, current):
    error = desired.T @ current - current.T @ desired
    return 0.5 * np.array([error[2, 1], error[0, 2], error[1, 0]])


def mixer(thrust, torque):
    mix = np.array([
        [1.0, 1.0, 1.0, 1.0],
        [dy for _, dy, _ in ROTORS],
        [-dx for dx, _, _ in ROTORS],
        [c for _, _, c in ROTORS],
    ])
    rotor_thrusts = np.linalg.inv(mix) @ np.array([thrust, *torque])
    return np.maximum(rotor_thrusts, 0.0)
