import math

import numpy as np

from auv_environmental_fields.temperature_sensor_node import rotate_vector_by_quaternion


def test_probe_offset_without_rotation():
    assert rotate_vector_by_quaternion((0.3, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)) == (0.3, 0.0, 0.0)


def test_probe_offset_rotates_with_vehicle_yaw():
    half = math.sqrt(0.5)
    rotated = rotate_vector_by_quaternion((0.3, 0.0, 0.0), (0.0, 0.0, half, half))
    np.testing.assert_allclose(rotated, (0.0, 0.3, 0.0), atol=1e-12)
