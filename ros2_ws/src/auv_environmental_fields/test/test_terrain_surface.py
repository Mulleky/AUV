import numpy as np

from auv_environmental_fields.terrain_surface import TerrainSurface, read_obj_vertices


def test_obj_world_offset_and_bounds(tmp_path):
    mesh = tmp_path / "floor.obj"
    mesh.write_text("v 0 0 -10\nv 2 0 -10\nv 0 2 -8\nv 2 2 -8\n")
    vertices = read_obj_vertices(mesh)
    assert vertices.shape == (4, 3)
    terrain = TerrainSurface.from_obj(mesh, 1.0, 1.0, world_offset=(5.0, -2.0, 3.0))
    assert terrain.bounds == {
        "x_min": 5.0, "x_max": 7.0, "y_min": -2.0,
        "y_max": 0.0, "z_min": -7.0, "z_max": 0.0,
    }


def test_water_classification_and_boundaries():
    terrain = TerrainSurface(
        [0.0, 2.0], [0.0, 2.0],
        np.array([[-10.0, -8.0], [-10.0, -8.0]]),
    )
    valid, floor = terrain.is_water(1.0, 1.0, -8.5)
    assert valid and floor == -9.0
    assert terrain.is_water(1.0, 1.0, -9.1)[0] is False
    assert terrain.is_water(1.0, 1.0, 0.1)[0] is False
    assert terrain.is_water(3.0, 1.0, -5.0)[0] is False


def test_surface_round_trip(tmp_path):
    terrain = TerrainSurface([0.0, 1.0], [0.0, 1.0], np.full((2, 2), -4.0), source_mesh="floor.obj")
    path = tmp_path / "surface.npz"
    terrain.save(path)
    loaded = TerrainSurface.load(path)
    np.testing.assert_allclose(loaded.heights, terrain.heights)
    assert loaded.source_mesh == "floor.obj"
