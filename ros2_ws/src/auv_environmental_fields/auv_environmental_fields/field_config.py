import yaml


def load_config(path):
    with open(path, "r") as file:
        config = yaml.safe_load(file)

    if config is None:
        raise ValueError("Configuration file is empty.")

    return config


def validate_world_bounds(config):
    if "world" not in config:
        raise ValueError("World configuration is not defined.")

    world = config["world"]

    required = [
        "x_min", "x_max",
        "y_min", "y_max",
        "z_min", "z_max"
    ]

    for key in required:
        if key not in world:
            raise ValueError(f"{key} is not defined.")

    if world["x_max"] <= world["x_min"]:
        raise ValueError("x_max must be greater than x_min.")

    if world["y_max"] <= world["y_min"]:
        raise ValueError("y_max must be greater than y_min.")

    if world["z_max"] <= world["z_min"]:
        raise ValueError("z_max must be greater than z_min.")

    return world


def validate_resolution(config):
    world = config["world"]

    required = [
        "resolution_x",
        "resolution_y",
        "resolution_z"
    ]

    for key in required:
        if key not in world:
            raise ValueError(f"{key} is not defined.")

        if world[key] <= 0:
            raise ValueError(f"{key} must be greater than zero.")

    return (
        world["resolution_x"],
        world["resolution_y"],
        world["resolution_z"]
    )


def calculate_grid_size(config):
    world = validate_world_bounds(config)
    dx, dy, dz = validate_resolution(config)

    nx = int((world["x_max"] - world["x_min"]) / dx) + 1
    ny = int((world["y_max"] - world["y_min"]) / dy) + 1
    nz = int((world["z_max"] - world["z_min"]) / dz) + 1

    return nx, ny, nz

# config = load_config(
#     "/home/carlos/dev/AUV/ros2_ws/config/environmental_fields.yaml"
# )

# world_bounds = validate_world_bounds(config)
# resolution = validate_resolution(config)
# grid_size = calculate_grid_size(config)

# print("World:", world_bounds)
# print("Resolution:", resolution)
# print("Grid size:", grid_size)