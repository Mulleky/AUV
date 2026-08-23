import argparse
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from .field_storage import build_temperature_field


def main():
    default_config = Path(get_package_share_directory("auv_environmental_fields")) / "config" / "environmental_fields.yaml"
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", type=Path, default=default_config)
    parser.add_argument("--output-root", type=Path, default=None)
    parser.add_argument("--seed", type=int, default=None)
    args = parser.parse_args()
    field, directory = build_temperature_field(args.config, args.output_root, args.seed)
    print(f"Generated terrain-aware temperature field {field.values.shape} in {directory}")
    print(f"Temperature range: {field.values.min():.3f} to {field.values.max():.3f} degC")
