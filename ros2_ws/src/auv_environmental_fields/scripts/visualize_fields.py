#!/usr/bin/env python3

import argparse
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import pyvista as pv

from auv_environmental_fields.field_config import load_config


def closest_index(values, target):
    return int(np.argmin(np.abs(values - target)))


def parse_args():
    package_root = Path(__file__).resolve().parents[1]

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--seed",
        type=int,
        default=100
    )

    parser.add_argument(
        "--config",
        type=Path,
        default=package_root / "config" / "environmental_fields.yaml"
    )

    parser.add_argument(
        "--data-root",
        type=Path,
        default=package_root / "data"
    )

    parser.add_argument(
        "--x",
        type=float,
        default=None
    )

    parser.add_argument(
        "--y",
        type=float,
        default=None
    )

    parser.add_argument(
        "--z",
        type=float,
        default=None
    )

    parser.add_argument(
        "--isosurfaces",
        type=int,
        default=8,
        help="Number of temperature isosurfaces to generate."
    )

    return parser.parse_args()


def main():
    args = parse_args()

    # ============================================================
    # LOAD CONFIGURATION
    # ============================================================

    config = load_config(str(args.config))

    world = config["world"]
    temperature_config = config["temperature"]

    # ============================================================
    # LOAD TEMPERATURE FIELD
    # ============================================================

    path = (
        args.data_root
        / f"seed_{args.seed}"
        / "ground_truth"
        / "temperature.npy"
    )

    field = np.load(path)

    nx, ny, nz = field.shape

    print(f"Loaded field: {path}")
    print(f"Shape: {field.shape}")
    print(f"Minimum temperature: {field.min():.3f} degC")
    print(f"Maximum temperature: {field.max():.3f} degC")
    print(f"Mean temperature: {field.mean():.3f} degC")

    # ============================================================
    # BUILD PHYSICAL COORDINATE ARRAYS
    # ============================================================

    x_values = np.linspace(
        world["x_min"],
        world["x_max"],
        nx
    )

    y_values = np.linspace(
        world["y_min"],
        world["y_max"],
        ny
    )

    z_values = np.linspace(
        world["z_min"],
        world["z_max"],
        nz
    )

    # ============================================================
    # CHOOSE SLICE LOCATIONS
    # ============================================================

    x_target = (
        args.x
        if args.x is not None
        else 0.5 * (
            world["x_min"]
            + world["x_max"]
        )
    )

    y_target = (
        args.y
        if args.y is not None
        else 0.5 * (
            world["y_min"]
            + world["y_max"]
        )
    )

    z_target = (
        args.z
        if args.z is not None
        else 0.5 * (
            world["z_min"]
            + world["z_max"]
        )
    )

    ix = closest_index(
        x_values,
        x_target
    )

    iy = closest_index(
        y_values,
        y_target
    )

    iz = closest_index(
        z_values,
        z_target
    )

    temp_min = float(field.min())
    temp_max = float(field.max())

    # ============================================================
    # XY SLICE
    # ============================================================

    plt.figure()

    image = plt.imshow(
        field[:, :, iz].T,
        origin="lower",
        extent=[
            x_values[0],
            x_values[-1],
            y_values[0],
            y_values[-1]
        ],
        aspect="equal",
        vmin=temp_min,
        vmax=temp_max
    )

    plt.xlabel("x [m]")
    plt.ylabel("y [m]")

    plt.title(
        f"Temperature XY Slice "
        f"at z = {z_values[iz]:.2f} m"
    )

    plt.colorbar(
        image,
        label="Temperature [degC]"
    )

    plt.tight_layout()

    # ============================================================
    # XZ SLICE
    # ============================================================

    plt.figure()

    image = plt.imshow(
        field[:, iy, :].T,
        origin="lower",
        extent=[
            x_values[0],
            x_values[-1],
            z_values[0],
            z_values[-1]
        ],
        aspect="auto",
        vmin=temp_min,
        vmax=temp_max
    )

    plt.xlabel("x [m]")
    plt.ylabel("z [m]")

    plt.title(
        f"Temperature XZ Slice "
        f"at y = {y_values[iy]:.2f} m"
    )

    plt.colorbar(
        image,
        label="Temperature [degC]"
    )

    plt.tight_layout()

    # ============================================================
    # YZ SLICE
    # ============================================================

    plt.figure()

    image = plt.imshow(
        field[ix, :, :].T,
        origin="lower",
        extent=[
            y_values[0],
            y_values[-1],
            z_values[0],
            z_values[-1]
        ],
        aspect="auto",
        vmin=temp_min,
        vmax=temp_max
    )

    plt.xlabel("y [m]")
    plt.ylabel("z [m]")

    plt.title(
        f"Temperature YZ Slice "
        f"at x = {x_values[ix]:.2f} m"
    )

    plt.colorbar(
        image,
        label="Temperature [degC]"
    )

    plt.tight_layout()

    # ============================================================
    # HISTOGRAM
    # ============================================================

    plt.figure()

    plt.hist(
        field.ravel(),
        bins=50
    )

    plt.xlabel(
        "Temperature [degC]"
    )

    plt.ylabel(
        "Voxel count"
    )

    plt.title(
        "Temperature Field Histogram"
    )

    plt.tight_layout()

    # ============================================================
    # TEMPERATURE VS DEPTH PROFILE
    # ============================================================

    temperature_profile = field[ix, iy, :]

    # Simulation convention:
    #
    # z = 0      -> surface
    # z < 0      -> underwater
    #
    # Therefore positive physical depth is:
    #
    # depth = -z

    depth_values = -z_values

    # Sort from surface downward.
    sort_indices = np.argsort(
        depth_values
    )

    depth_profile = depth_values[
        sort_indices
    ]

    temperature_profile = temperature_profile[
        sort_indices
    ]

    # ============================================================
    # THEORETICAL BACKGROUND STRATIFICATION
    # ============================================================

    surface_temperature = float(
        temperature_config.get(
            "surface_temperature",
            22.0
        )
    )

    deep_temperature = float(
        temperature_config.get(
            "deep_temperature",
            8.0
        )
    )

    thermocline_depth = float(
        temperature_config.get(
            "thermocline_depth",
            12.0
        )
    )

    thermocline_thickness = float(
        temperature_config.get(
            "thermocline_thickness",
            3.0
        )
    )

    theoretical_profile = (
        deep_temperature
        +
        0.5
        * (
            surface_temperature
            - deep_temperature
        )
        * (
            1.0
            -
            np.tanh(
                (
                    depth_profile
                    - thermocline_depth
                )
                / thermocline_thickness
            )
        )
    )

    # ============================================================
    # PLOT TEMPERATURE VS DEPTH
    # ============================================================

    plt.figure(
        figsize=(6, 8)
    )

    plt.plot(
        temperature_profile,
        depth_profile,
        linewidth=2,
        label="Generated field"
    )

    plt.plot(
        theoretical_profile,
        depth_profile,
        linestyle="--",
        linewidth=2,
        label="Background stratification"
    )

    plt.xlabel(
        "Temperature [degC]"
    )

    plt.ylabel(
        "Depth below surface [m]"
    )

    plt.title(
        f"Temperature vs Depth\n"
        f"x = {x_values[ix]:.2f} m, "
        f"y = {y_values[iy]:.2f} m"
    )

    # Oceanographic convention:
    # surface at the top and depth increasing downward.
    plt.gca().invert_yaxis()

    plt.grid(True)

    plt.legend()

    plt.tight_layout()

    # ============================================================
    # BUILD PYVISTA 3D GRID
    # ============================================================

    dx = (
        x_values[1] - x_values[0]
        if nx > 1
        else 1.0
    )

    dy = (
        y_values[1] - y_values[0]
        if ny > 1
        else 1.0
    )

    dz = (
        z_values[1] - z_values[0]
        if nz > 1
        else 1.0
    )

    grid = pv.ImageData()

    grid.dimensions = (
        nx,
        ny,
        nz
    )

    grid.origin = (
        x_values[0],
        y_values[0],
        z_values[0]
    )

    grid.spacing = (
        dx,
        dy,
        dz
    )

    # VTK expects structured-grid point data
    # flattened in Fortran order.
    grid.point_data[
        "temperature"
    ] = field.flatten(
        order="F"
    )

    # ============================================================
    # 3D VOLUME RENDERING
    # ============================================================

    volume_plotter = pv.Plotter()

    volume_plotter.add_volume(
        grid,
        scalars="temperature",
        opacity="sigmoid",
        shade=True,
        scalar_bar_args={
            "title": "Temperature [degC]"
        }
    )

    volume_plotter.add_axes()

    volume_plotter.show_bounds(
        xlabel="X [m]",
        ylabel="Y [m]",
        zlabel="Z [m]",
        grid="back",
        location="outer"
    )

    volume_plotter.add_text(
        f"3D Temperature Volume - Seed {args.seed}",
        position="upper_left",
        font_size=12
    )

    # ============================================================
    # 3D ISOSURFACES
    # ============================================================

    if args.isosurfaces < 1:
        raise ValueError(
            "--isosurfaces must be at least 1."
        )

    contour_values = np.linspace(
        temp_min,
        temp_max,
        args.isosurfaces + 2
    )[1:-1]

    contours = grid.contour(
        isosurfaces=contour_values,
        scalars="temperature"
    )

    contour_plotter = pv.Plotter()

    contour_plotter.add_mesh(
        contours,
        scalars="temperature",
        opacity=0.65,
        smooth_shading=True,
        scalar_bar_args={
            "title": "Temperature [degC]"
        }
    )

    contour_plotter.add_axes()

    contour_plotter.show_bounds(
        xlabel="X [m]",
        ylabel="Y [m]",
        zlabel="Z [m]",
        grid="back",
        location="outer"
    )

    contour_plotter.add_text(
        f"Temperature Isosurfaces - Seed {args.seed}",
        position="upper_left",
        font_size=12
    )

    # ============================================================
    # 3D ORTHOGONAL SLICES
    # ============================================================

    slice_plotter = pv.Plotter()

    slices = grid.slice_orthogonal(
        x=x_values[ix],
        y=y_values[iy],
        z=z_values[iz]
    )

    slice_plotter.add_mesh(
        slices,
        scalars="temperature",
        scalar_bar_args={
            "title": "Temperature [degC]"
        }
    )

    outline = grid.outline()

    slice_plotter.add_mesh(
        outline
    )

    slice_plotter.add_axes()

    slice_plotter.show_bounds(
        xlabel="X [m]",
        ylabel="Y [m]",
        zlabel="Z [m]",
        grid="back",
        location="outer"
    )

    slice_plotter.add_text(
        "3D Orthogonal Temperature Slices",
        position="upper_left",
        font_size=12
    )

    # ============================================================
    # DISPLAY EVERYTHING
    # ============================================================

    # Keep Matplotlib figures visible while the PyVista
    # windows are opened sequentially.
    plt.show(
        block=False
    )

    volume_plotter.show()

    contour_plotter.show()

    slice_plotter.show()

    # Keep Matplotlib windows alive after PyVista closes.
    plt.show()


if __name__ == "__main__":
    main()