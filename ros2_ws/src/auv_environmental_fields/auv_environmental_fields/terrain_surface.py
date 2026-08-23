from pathlib import Path

import numpy as np
from scipy.interpolate import griddata


def read_obj_vertices(path):
    """Read XYZ vertices from an OBJ without loading faces or materials."""
    vertices = []
    with Path(path).open("r", encoding="utf-8", errors="ignore") as stream:
        for line in stream:
            if not line.startswith("v "):
                continue
            parts = line.split()
            if len(parts) >= 4:
                vertices.append((float(parts[1]), float(parts[2]), float(parts[3])))
    if not vertices:
        raise ValueError(f"No vertices found in terrain mesh: {path}")
    return np.asarray(vertices, dtype=np.float64)


class TerrainSurface:
    """A regular 2.5D seafloor height map in the Gazebo world frame."""

    def __init__(self, x_values, y_values, heights, water_surface_z=0.0,
                 source_mesh="", world_offset=(0.0, 0.0, 0.0), minimum_z=None):
        self.x_values = np.asarray(x_values, dtype=np.float64)
        self.y_values = np.asarray(y_values, dtype=np.float64)
        self.heights = np.asarray(heights, dtype=np.float64)
        self.water_surface_z = float(water_surface_z)
        self.source_mesh = str(source_mesh)
        self.world_offset = tuple(float(value) for value in world_offset)
        self.minimum_z = float(np.min(self.heights) if minimum_z is None else minimum_z)
        expected = (len(self.x_values), len(self.y_values))
        if self.heights.shape != expected:
            raise ValueError(f"Height map shape {self.heights.shape} != {expected}")

    @classmethod
    def from_obj(cls, path, resolution_x, resolution_y, water_surface_z=0.0,
                 world_offset=(0.0, 0.0, 0.0)):
        vertices = read_obj_vertices(path)
        vertices += np.asarray(world_offset, dtype=np.float64)
        x_min, y_min, _ = vertices.min(axis=0)
        x_max, y_max, _ = vertices.max(axis=0)
        nx = int(np.ceil((x_max - x_min) / resolution_x)) + 1
        ny = int(np.ceil((y_max - y_min) / resolution_y)) + 1
        x_values = np.linspace(x_min, x_max, nx)
        y_values = np.linspace(y_min, y_max, ny)
        grid_x, grid_y = np.meshgrid(x_values, y_values, indexing="ij")
        points = vertices[:, :2]
        heights = griddata(points, vertices[:, 2], (grid_x, grid_y), method="linear")
        missing = np.isnan(heights)
        if np.any(missing):
            heights[missing] = griddata(
                points, vertices[:, 2], (grid_x[missing], grid_y[missing]),
                method="nearest"
            )
        return cls(
            x_values, y_values, heights, water_surface_z, path, world_offset,
            minimum_z=float(np.min(vertices[:, 2])),
        )

    @property
    def bounds(self):
        return {
            "x_min": float(self.x_values[0]),
            "x_max": float(self.x_values[-1]),
            "y_min": float(self.y_values[0]),
            "y_max": float(self.y_values[-1]),
            "z_min": self.minimum_z,
            "z_max": self.water_surface_z,
        }

    def height_at(self, x, y):
        if not (self.x_values[0] <= x <= self.x_values[-1] and
                self.y_values[0] <= y <= self.y_values[-1]):
            raise ValueError("Position is outside the terrain footprint.")
        fx = (x - self.x_values[0]) / (self.x_values[-1] - self.x_values[0]) * (len(self.x_values) - 1)
        fy = (y - self.y_values[0]) / (self.y_values[-1] - self.y_values[0]) * (len(self.y_values) - 1)
        x0, y0 = int(np.floor(fx)), int(np.floor(fy))
        x1, y1 = min(x0 + 1, len(self.x_values) - 1), min(y0 + 1, len(self.y_values) - 1)
        tx, ty = fx - x0, fy - y0
        h0 = self.heights[x0, y0] * (1.0 - tx) + self.heights[x1, y0] * tx
        h1 = self.heights[x0, y1] * (1.0 - tx) + self.heights[x1, y1] * tx
        return float(h0 * (1.0 - ty) + h1 * ty)

    def is_water(self, x, y, z):
        try:
            floor_z = self.height_at(x, y)
        except ValueError:
            return False, None
        return floor_z <= z <= self.water_surface_z, floor_z

    def water_mask(self, z_values):
        z = np.asarray(z_values, dtype=np.float64)[None, None, :]
        return (z >= self.heights[:, :, None]) & (z <= self.water_surface_z)

    def save(self, path):
        np.savez_compressed(
            path, x_values=self.x_values, y_values=self.y_values,
            heights=self.heights, water_surface_z=self.water_surface_z,
            source_mesh=self.source_mesh, world_offset=self.world_offset,
            minimum_z=self.minimum_z,
        )

    @classmethod
    def load(cls, path):
        data = np.load(path, allow_pickle=False)
        return cls(
            data["x_values"], data["y_values"], data["heights"],
            float(data["water_surface_z"]), str(data["source_mesh"]),
            tuple(data["world_offset"]),
            float(data["minimum_z"]) if "minimum_z" in data else None,
        )
