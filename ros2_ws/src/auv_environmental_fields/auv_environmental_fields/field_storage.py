from pathlib import Path

import numpy as np
import yaml

from .field_config import load_config
from .temperature_field import TemperatureField
from .terrain_surface import TerrainSurface


def default_data_root(config_path):
    return Path(config_path).resolve().parent.parent / "data"


def build_temperature_field(config_path, output_root=None, seed=None):
    config = load_config(str(config_path))
    master_seed = int(config["simulation"]["seed"] if seed is None else seed)
    world = dict(config["world"])
    terrain = TerrainSurface.from_obj(
        world["terrain_mesh"],
        float(world["resolution_x"]), float(world["resolution_y"]),
        float(world.get("water_surface_z", 0.0)),
        tuple(world.get("terrain_world_offset", (0.0, 0.0, 0.0))),
    )
    if world.get("derive_bounds_from_terrain", True):
        world.update(terrain.bounds)
    field = TemperatureField(world, config["temperature"], master_seed)
    field.set_terrain_surface(terrain)
    field.generate()

    root = Path(output_root) if output_root else default_data_root(config_path)
    directory = root / f"seed_{master_seed}" / "ground_truth"
    directory.mkdir(parents=True, exist_ok=True)
    field.save(directory / "temperature.npy")
    terrain.save(directory / "terrain_surface.npz")
    np.save(directory / "water_mask.npy", terrain.water_mask(field.z_values))
    metadata = {
        **field.get_metadata(),
        "terrain_surface": "terrain_surface.npz",
        "water_mask": "water_mask.npy",
        "terrain_source_mesh": terrain.source_mesh,
        "terrain_world_offset": list(terrain.world_offset),
    }
    with (directory / "temperature_metadata.yaml").open("w") as stream:
        yaml.safe_dump(metadata, stream, sort_keys=False)
    return field, directory


def load_temperature_field(config_path, data_root=None, seed=None,
                           generate_if_missing=False):
    config = load_config(str(config_path))
    master_seed = int(config["simulation"]["seed"] if seed is None else seed)
    root = Path(data_root) if data_root else default_data_root(config_path)
    directory = root / f"seed_{master_seed}" / "ground_truth"
    array_path = directory / "temperature.npy"
    metadata_path = directory / "temperature_metadata.yaml"
    terrain_path = directory / "terrain_surface.npz"
    if not (array_path.exists() and metadata_path.exists() and terrain_path.exists()):
        if not generate_if_missing:
            raise FileNotFoundError(
                f"Terrain-aware field not found in {directory}; run generate_fields first "
                "or set generate_if_missing:=true."
            )
        return build_temperature_field(config_path, root, master_seed)

    with metadata_path.open("r") as stream:
        metadata = yaml.safe_load(stream)
    world = {
        "x_min": metadata["x_min"], "x_max": metadata["x_max"],
        "y_min": metadata["y_min"], "y_max": metadata["y_max"],
        "z_min": metadata["z_min"], "z_max": metadata["z_max"],
        "resolution_x": metadata["dx"], "resolution_y": metadata["dy"],
        "resolution_z": metadata["dz"],
    }
    field = TemperatureField(world, config["temperature"], master_seed)
    field.load(array_path)
    if field.values.shape != (len(field.x_values), len(field.y_values), len(field.z_values)):
        raise ValueError("Saved field shape does not match its metadata.")
    field.set_terrain_surface(TerrainSurface.load(terrain_path))
    return field, directory
