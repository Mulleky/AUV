from launch import LaunchDescription
from launch.actions import ExecuteProcess, SetEnvironmentVariable


PX4_DIR = "/home/carlos/dev/PX4-Autopilot"

WORLD = (
    PX4_DIR
    + "/Tools/simulation/gz/worlds/axial_seamount.sdf"
)

GZ_MODELS = (
    PX4_DIR
    + "/Tools/simulation/gz/models"
)

GZ_WORLDS = (
    PX4_DIR
    + "/Tools/simulation/gz/worlds"
)

UNDERWATER_CAMERA_PLUGIN = (
    "/home/carlos/dev/AUV/"
    "plugins/underwater_camera_system/build"
)


def generate_launch_description():

    return LaunchDescription([

        SetEnvironmentVariable(
            name="GZ_SIM_RESOURCE_PATH",
            value=f"{GZ_MODELS}:{GZ_WORLDS}",
        ),

        SetEnvironmentVariable(
            name="GZ_SIM_SYSTEM_PLUGIN_PATH",
            value=UNDERWATER_CAMERA_PLUGIN,
        ),

        ExecuteProcess(
            cmd=[
                "gz",
                "sim",
                "-r",
                WORLD,
            ],
            output="screen",
        ),

    ])
