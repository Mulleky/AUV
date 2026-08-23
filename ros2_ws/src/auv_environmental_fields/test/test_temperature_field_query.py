import numpy as np
import pytest

from auv_environmental_fields.temperature_field import TemperatureField
from auv_environmental_fields.terrain_surface import TerrainSurface


def test_exact_endpoints_and_terrain_aware_query():
    world = {
        "x_min": 0.0, "x_max": 2.0, "y_min": 0.0, "y_max": 2.0,
        "z_min": -2.7, "z_max": 0.0,
        "resolution_x": 1.0, "resolution_y": 1.0, "resolution_z": 1.0,
    }
    field = TemperatureField(world, {}, 100)
    field.values = field.X + field.Y + field.Z
    terrain = TerrainSurface(field.x_values, field.y_values, np.full((3, 3), -2.0))
    field.set_terrain_surface(terrain)
    assert field.z_values[0] == -2.7
    assert field.z_values[-1] == 0.0
    assert field.query(1.0, 1.0, -1.0) == pytest.approx(1.0)
    with pytest.raises(ValueError, match="outside the water volume"):
        field.query(1.0, 1.0, -2.1)
