import numpy as np

from auv_environmental_fields.field_utils import (
    create_coordinate_grid,
    trilinear_interpolate
)


def main():
    x_min, x_max, dx = -5.0, 5.0, 1.0
    y_min, y_max, dy = -4.0, 4.0, 1.0
    z_min, z_max, dz = -10.0, 0.0, 1.0

    _, _, _, X, Y, Z = create_coordinate_grid(
        x_min, x_max,
        y_min, y_max,
        z_min, z_max,
        dx, dy, dz
    )

    field = X + Y + Z

    rng = np.random.default_rng(1234)
    errors = []

    for _ in range(100):
        x = rng.uniform(x_min, x_max)
        y = rng.uniform(y_min, y_max)
        z = rng.uniform(z_min, z_max)

        predicted = trilinear_interpolate(
            field,
            x, y, z,
            x_min=x_min,
            y_min=y_min,
            z_min=z_min,
            dx=dx,
            dy=dy,
            dz=dz
        )

        expected = x + y + z
        errors.append(abs(predicted - expected))

    max_error = max(errors)
    print(f"Maximum interpolation error: {max_error:.3e}")

    if max_error < 1e-10:
        print("PASS")
    else:
        raise AssertionError("Interpolation error is too large.")


if __name__ == "__main__":
    main()
