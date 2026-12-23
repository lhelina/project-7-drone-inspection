import math
import sys

import numpy as np


sys.path.insert(0, "src/attitude_control")

from attitude_control.attitude_math import (  # noqa: E402
    euler_to_matrix,
    mixer,
    orientation_error,
)


def test_euler_to_matrix_identity():
    assert np.allclose(euler_to_matrix(0.0, 0.0, 0.0), np.eye(3))


def test_orientation_error_is_zero_for_matching_attitudes():
    matrix = euler_to_matrix(math.radians(5), math.radians(-3), math.radians(20))
    assert np.linalg.norm(orientation_error(matrix, matrix)) < 1e-9


def test_hover_mixer_returns_equal_thrust():
    rotor_thrusts = mixer(20.0, np.zeros(3))
    assert np.allclose(rotor_thrusts, 5.0)
    assert np.allclose(np.sum(rotor_thrusts), 20.0)


def test_mixer_keeps_rotor_thrusts_nonnegative():
    rotor_thrusts = mixer(4.0, np.array([10.0, 0.0, 0.0]))
    assert np.all(rotor_thrusts >= 0.0)
