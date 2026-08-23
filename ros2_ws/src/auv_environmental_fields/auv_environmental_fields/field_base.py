import numpy as np


class ScalarField3D:

    def __init__(
        self,
        name,
        x_min,
        x_max,
        y_min,
        y_max,
        z_min,
        z_max,
        dx,
        dy,
        dz,
        seed=None
    ):
        self.name = name

        self.x_min = x_min
        self.x_max = x_max

        self.y_min = y_min
        self.y_max = y_max

        self.z_min = z_min
        self.z_max = z_max

        self.dx = dx
        self.dy = dy
        self.dz = dz

        self.seed = seed

        # Coordinate arrays
        self.x_values = np.arange(x_min, x_max + dx, dx)
        self.y_values = np.arange(y_min, y_max + dy, dy)
        self.z_values = np.arange(z_min, z_max + dz, dz)

        # Ground-truth field values
        self.values = None


    def generate(self):
        raise NotImplementedError(
            "generate() must be implemented by a child field class."
        )


    def query(self, x, y, z):
        if self.values is None:
            raise ValueError(
                "Field has not been generated or loaded yet."
            )

        raise NotImplementedError(
            "query() will be implemented after trilinear interpolation is available."
        )


    def save(self, path):
        if self.values is None:
            raise ValueError(
                "Cannot save field because no field values exist."
            )

        np.save(path, self.values)


    def load(self, path):
        self.values = np.load(path)


    def get_metadata(self):
        return {
            "name": self.name,
            "seed": self.seed,

            "x_min": self.x_min,
            "x_max": self.x_max,

            "y_min": self.y_min,
            "y_max": self.y_max,

            "z_min": self.z_min,
            "z_max": self.z_max,

            "dx": self.dx,
            "dy": self.dy,
            "dz": self.dz,

            "nx": len(self.x_values),
            "ny": len(self.y_values),
            "nz": len(self.z_values)
        }