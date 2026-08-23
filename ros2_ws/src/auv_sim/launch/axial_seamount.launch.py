import os

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


PX4_DIR = "/home/carlos/dev/PX4-Autopilot"

GZ_RESOURCE_PATH = (
    "/home/carlos/dev/PX4-Autopilot/Tools/simulation/gz/models:"
    "/home/carlos/dev/PX4-Autopilot/Tools/simulation/gz/worlds"
)

GZ_PLUGIN_PATH = (
    "/home/carlos/dev/AUV/plugins/underwater_camera_system/build:"
    "/home/carlos/dev/AUV/plugins/ocean_current_system/build:"
    "/home/carlos/dev/AUV/plugins/buoyancy_system/build:"
    "/home/carlos/dev/AUV/plugins/thruster_system/build"
)


def generate_launch_description():
    bag_directory = "/home/carlos/dev/AUV/rosbags"
    os.makedirs(bag_directory, exist_ok=True)

    return LaunchDescription([

        DeclareLaunchArgument(
            "enable_temperature_environment",
            default_value="false",
            description="Start the terrain-aware temperature sensor and RViz stack.",
        ),

        DeclareLaunchArgument(
            "model_name",
            default_value="glider_slocum",
        ),

        DeclareLaunchArgument("temperature_data_root", default_value=""),

        DeclareLaunchArgument("generate_if_missing", default_value="false"),

        DeclareLaunchArgument("use_rviz", default_value="true"),

        DeclareLaunchArgument(
            "record_temperature_bag",
            default_value="false",
            description="Record temperature topics to a timestamped rosbag.",
        ),

        SetEnvironmentVariable(
            name="PATH",
            # ROS Jazzy prepends a vendor-only gz CLI which has no `sim`
            # command. PX4 must discover the system Gazebo Harmonic CLI.
            value="/usr/bin:" + os.environ.get("PATH", ""),
        ),

        SetEnvironmentVariable(
            name="GZ_CONFIG_PATH",
            value="/usr/share/gz",
        ),

        SetEnvironmentVariable(
            name="GZ_SIM_RESOURCE_PATH",
            value=GZ_RESOURCE_PATH,
        ),

        SetEnvironmentVariable(
            name="GZ_SIM_SYSTEM_PLUGIN_PATH",
            value=GZ_PLUGIN_PATH,
        ),

        ExecuteProcess(
            cmd=[PX4_DIR + "/build/px4_sitl_default/bin/px4"],
            cwd=PX4_DIR,
            additional_env={
                "PX4_SYS_AUTOSTART": "22000",
                "PX4_GZ_WORLD": "axial_seamount",
                "PX4_GZ_MODEL_NAME": LaunchConfiguration("model_name"),
            },
            output="screen",
        ),

        ExecuteProcess(
            cmd=[
                "ros2", "bag", "record",
                "--use-sim-time",
                "--topics",
                "/environment/temperature_ground_truth",
                "/environment/temperature_markers",
                "/auv/environment/temperature_sample",
                "/auv/environment/temperature_trail",
            ],
            cwd=bag_directory,
            condition=IfCondition(LaunchConfiguration("record_temperature_bag")),
            output="screen",
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare("auv_environmental_fields"),
                    "launch",
                    "temperature_environment.launch.py",
                ])
            ),
            condition=IfCondition(LaunchConfiguration("enable_temperature_environment")),
            launch_arguments={
                "model_name": LaunchConfiguration("model_name"),
                "data_root": LaunchConfiguration("temperature_data_root"),
                "generate_if_missing": LaunchConfiguration("generate_if_missing"),
                "use_rviz": LaunchConfiguration("use_rviz"),
            }.items(),
        ),

    ])
