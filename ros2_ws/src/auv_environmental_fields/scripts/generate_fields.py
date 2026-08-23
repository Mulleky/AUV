#!/usr/bin/env python3

import argparse
from pathlib import Path

import numpy as np
import yaml

from auv_environmental_fields.field_config import load_config
from auv_environmental_fields.temperature_field import TemperatureField
from auv_environmental_fields.terrain_surface import TerrainSurface


def parse_args():
    package_root = Path(__file__).resolve().parents[1]

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--config",
        type=Path,
        default=package_root / "config" / "environmental_fields.yaml"
    )

    parser.add_argument(
        "--seed",
        type=int,
        default=None
    )

    parser.add_argument(
        "--output-root",
        type=Path,
        default=package_root / "data"
    )

    return parser.parse_args()


def main():
    args = parse_args()

    config = load_config(str(args.config))

    if args.seed is None:
        master_seed = int(config["simulation"]["seed"])
    else:
        master_seed = int(args.seed)

    if not config["temperature"].get("enabled", True):
        raise ValueError(
            "temperature.enabled is false in environment_fields.yaml"
        )

    world_config = dict(config["world"])
    terrain = None
    if world_config.get("derive_bounds_from_terrain", False):
        terrain = TerrainSurface.from_obj(
            world_config["terrain_mesh"],
            float(world_config["resolution_x"]),
            float(world_config["resolution_y"]),
            float(world_config.get("water_surface_z", 0.0)),
            tuple(world_config.get("terrain_world_offset", (0.0, 0.0, 0.0))),
        )
        world_config.update(terrain.bounds)

    field = TemperatureField(
        world_config=world_config,
        temperature_config=config["temperature"],
        master_seed=master_seed
    )

    values = field.generate()

    run_dir = args.output_root / f"seed_{master_seed}"
    ground_truth_dir = run_dir / "ground_truth"
    ground_truth_dir.mkdir(parents=True, exist_ok=True)

    array_path = ground_truth_dir / "temperature.npy"
    metadata_path = ground_truth_dir / "temperature_metadata.yaml"

    field.save(array_path)
    if terrain is not None:
        terrain_path = ground_truth_dir / "terrain_surface.npz"
        mask_path = ground_truth_dir / "water_mask.npy"
        terrain.save(terrain_path)
        np.save(mask_path, terrain.water_mask(field.z_values))
        field.set_terrain_surface(terrain)

    with open(metadata_path, "w") as file:
        yaml.safe_dump(
            {
                **field.get_metadata(),
                "terrain_surface": "terrain_surface.npz" if terrain else None,
                "water_mask": "water_mask.npy" if terrain else None,
                "terrain_source_mesh": terrain.source_mesh if terrain else None,
                "terrain_world_offset": list(terrain.world_offset) if terrain else None,
            },
            file,
            sort_keys=False
        )

    print("Temperature field generated.")
    print(f"Master seed: {master_seed}")
    print(f"Field seed: {field.seed}")
    print(f"Shape: {values.shape}")
    print(f"Minimum: {values.min():.3f} degC")
    print(f"Maximum: {values.max():.3f} degC")
    print(f"Mean: {values.mean():.3f} degC")
    print(f"Saved: {array_path}")
    print(f"Metadata: {metadata_path}")


if __name__ == "__main__":
    main()
