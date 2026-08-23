from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    model_name = LaunchConfiguration("model_name")
    config_path = LaunchConfiguration("config_path")
    data_root = LaunchConfiguration("data_root")
    generate = LaunchConfiguration("generate_if_missing")
    use_rviz = LaunchConfiguration("use_rviz")
    odometry_topic = PythonExpression(["'/model/' + '", model_name, "' + '/odometry'"])
    odometry_bridge = PythonExpression([
        "'/model/' + '", model_name,
        "' + '/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry'",
    ])
    return LaunchDescription([
        DeclareLaunchArgument("model_name", default_value="glider_slocum"),
        DeclareLaunchArgument(
            "config_path",
            default_value=PathJoinSubstitution([FindPackageShare("auv_environmental_fields"), "config", "environmental_fields.yaml"]),
        ),
        DeclareLaunchArgument("data_root", default_value=""),
        DeclareLaunchArgument("generate_if_missing", default_value="false"),
        DeclareLaunchArgument("use_rviz", default_value="true"),
        Node(
            package="ros_gz_bridge", executable="parameter_bridge", name="temperature_gz_bridge",
            arguments=[
                odometry_bridge,
                "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
                "/underwater_camera/image@sensor_msgs/msg/Image[gz.msgs.Image",
                "/underwater_camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image",
                "/underwater_camera/simulated_image@sensor_msgs/msg/Image[gz.msgs.Image",
                "/underwater_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
            ], output="screen",
        ),
        Node(
            package="auv_environmental_fields", executable="environmental_field_server",
            parameters=[{"config_path": config_path, "data_root": data_root,
                         "generate_if_missing": generate, "use_sim_time": True}], output="screen",
        ),
        Node(
            package="auv_environmental_fields", executable="temperature_sensor",
            parameters=[{"odometry_topic": odometry_topic, "use_sim_time": True}], output="screen",
        ),
        Node(
            package="auv_environmental_fields", executable="temperature_visualizer",
            parameters=[{"config_path": config_path, "data_root": data_root,
                         "generate_if_missing": generate, "odometry_topic": odometry_topic,
                         "use_sim_time": True}], output="screen",
        ),
        Node(
            package="rviz2", executable="rviz2", condition=IfCondition(use_rviz),
            arguments=["-d", PathJoinSubstitution([FindPackageShare("auv_environmental_fields"), "rviz", "temperature_environment.rviz"])],
            parameters=[{"use_sim_time": True}], output="screen",
        ),
    ])
