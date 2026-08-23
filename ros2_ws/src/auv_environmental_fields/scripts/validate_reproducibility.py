#!/usr/bin/env python3

import argparse
from pathlib import Path

import numpy as np

from auv_environmental_fields.field_config import load_config
from auv_environmental_fields.temperature_field import TemperatureField


def parse_args():
    package_root = Path(__file__).resolve().parents[1]

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--config",
        type=Path,
        default=package_root / "config" / "environmental_fields.yaml"
    )

    parser.add_argument("--seed-a", type=int, default=100)
    parser.add_argument("--seed-b", type=int, default=101)

    return parser.parse_args()


def generate(config, seed):
    field = TemperatureField(
        world_config=config["world"],
        temperature_config=config["temperature"],
        master_seed=seed
    )
    return field.generate()


def describe(label, values):
    print(
        f"{label}: "
        f"shape={values.shape}, "
        f"min={values.min():.3f}, "
        f"max={values.max():.3f}, "
        f"mean={values.mean():.3f}, "
        f"std={values.std():.3f}"
    )


def main():
    args = parse_args()
    config = load_config(str(args.config))

    field_a1 = generate(config, args.seed_a)
    field_a2 = generate(config, args.seed_a)
    field_b = generate(config, args.seed_b)

    same_seed_identical = np.array_equal(
        field_a1,
        field_a2
    )

    different_seed_different = not np.array_equal(
        field_a1,
        field_b
    )

    describe(f"seed {args.seed_a} run 1", field_a1)
    describe(f"seed {args.seed_a} run 2", field_a2)
    describe(f"seed {args.seed_b}", field_b)

    print()
    print(
        f"Same seed is identical: "
        f"{same_seed_identical}"
    )

    print(
        f"Different seed is different: "
        f"{different_seed_different}"
    )

    if not same_seed_identical:
        raise AssertionError(
            "Same seed did not reproduce the same field."
        )

    if not different_seed_different:
        raise AssertionError(
            "Different seeds produced identical fields."
        )

    print("PASS: seeded field generation is reproducible.")


if __name__ == "__main__":
    main()
