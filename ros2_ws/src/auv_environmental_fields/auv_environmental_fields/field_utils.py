import hashlib
import numpy as np


def create_rng(seed):
    return np.random.default_rng(seed)


def create_subseed(master_seed, field_name):
    text = f"{master_seed}:{field_name}".encode("utf-8")
    digest = hashlib.sha256(text).digest()
    return int.from_bytes(digest[:4], byteorder="big", signed=False)


def create_coordinate_grid(
    x_min, x_max,
    y_min, y_max,
    z_min, z_max,
    dx, dy, dz
):
    if dx <= 0 or dy <= 0 or dz <= 0:
        raise ValueError("Grid resolutions must be greater than zero.")

    nx = int(round((x_max - x_min) / dx)) + 1
    ny = int(round((y_max - y_min) / dy)) + 1
    nz = int(round((z_max - z_min) / dz)) + 1

    x_values = np.linspace(x_min, x_max, nx)
    y_values = np.linspace(y_min, y_max, ny)
    z_values = np.linspace(z_min, z_max, nz)

    X, Y, Z = np.meshgrid(
        x_values,
        y_values,
        z_values,
        indexing="ij"
    )

    return x_values, y_values, z_values, X, Y, Z


def effective_spacing(values):
    """Return the uniform spacing of a coordinate array."""
    if len(values) < 2:
        raise ValueError("A coordinate axis must contain at least two values.")
    return float(values[-1] - values[0]) / float(len(values) - 1)


def position_to_fractional_index(
    x, y, z,
    x_min, y_min, z_min,
    dx, dy, dz
):
    fx = (x - x_min) / dx
    fy = (y - y_min) / dy
    fz = (z - z_min) / dz
    return fx, fy, fz


def trilinear_interpolate(
    field,
    x, y, z,
    *,
    x_min, y_min, z_min,
    dx, dy, dz
):
    if field.ndim != 3:
        raise ValueError("field must be a 3D NumPy array.")

    nx, ny, nz = field.shape

    fx, fy, fz = position_to_fractional_index(
        x, y, z,
        x_min, y_min, z_min,
        dx, dy, dz
    )

    eps = 1e-10

    if not (-eps <= fx <= nx - 1 + eps):
        raise ValueError(f"x={x} is outside the field.")
    if not (-eps <= fy <= ny - 1 + eps):
        raise ValueError(f"y={y} is outside the field.")
    if not (-eps <= fz <= nz - 1 + eps):
        raise ValueError(f"z={z} is outside the field.")

    fx = float(np.clip(fx, 0.0, nx - 1))
    fy = float(np.clip(fy, 0.0, ny - 1))
    fz = float(np.clip(fz, 0.0, nz - 1))

    x0 = int(np.floor(fx))
    y0 = int(np.floor(fy))
    z0 = int(np.floor(fz))

    x1 = min(x0 + 1, nx - 1)
    y1 = min(y0 + 1, ny - 1)
    z1 = min(z0 + 1, nz - 1)

    tx = fx - x0
    ty = fy - y0
    tz = fz - z0

    c000 = field[x0, y0, z0]
    c100 = field[x1, y0, z0]
    c010 = field[x0, y1, z0]
    c110 = field[x1, y1, z0]
    c001 = field[x0, y0, z1]
    c101 = field[x1, y0, z1]
    c011 = field[x0, y1, z1]
    c111 = field[x1, y1, z1]

    c00 = c000 * (1 - tx) + c100 * tx
    c10 = c010 * (1 - tx) + c110 * tx
    c01 = c001 * (1 - tx) + c101 * tx
    c11 = c011 * (1 - tx) + c111 * tx

    c0 = c00 * (1 - ty) + c10 * ty
    c1 = c01 * (1 - ty) + c11 * ty

    return float(c0 * (1 - tz) + c1 * tz)


def generate_gaussian_blob_3d(
    X, Y, Z,
    center_x, center_y, center_z,
    sigma_x, sigma_y, sigma_z,
    amplitude
):
    if sigma_x <= 0 or sigma_y <= 0 or sigma_z <= 0:
        raise ValueError("Gaussian sigmas must be greater than zero.")

    exponent = -0.5 * (
        ((X - center_x) / sigma_x) ** 2
        + ((Y - center_y) / sigma_y) ** 2
        + ((Z - center_z) / sigma_z) ** 2
    )

    return amplitude * np.exp(exponent)
