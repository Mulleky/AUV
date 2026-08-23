from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from auv_environmental_interfaces.srv import QueryTemperature
from rclpy.node import Node

from .field_storage import load_temperature_field


class EnvironmentalFieldServer(Node):
    def __init__(self):
        super().__init__("environmental_field_server")
        share = Path(get_package_share_directory("auv_environmental_fields"))
        self.declare_parameter("config_path", str(share / "config" / "environmental_fields.yaml"))
        self.declare_parameter("data_root", "")
        self.declare_parameter("seed", -1)
        self.declare_parameter("generate_if_missing", False)
        config_path = self.get_parameter("config_path").value
        data_root = self.get_parameter("data_root").value or None
        seed_value = int(self.get_parameter("seed").value)
        self.field, directory = load_temperature_field(
            config_path, data_root, None if seed_value < 0 else seed_value,
            bool(self.get_parameter("generate_if_missing").value),
        )
        self.service = self.create_service(
            QueryTemperature, "/environment/query_temperature", self.query_temperature
        )
        self.get_logger().info(f"Serving temperature field from {directory}")

    def query_temperature(self, request, response):
        point = request.position
        try:
            response.temperature = self.field.query(point.x, point.y, point.z)
            response.valid = True
            response.message = ""
        except ValueError as error:
            response.valid = False
            response.temperature = float("nan")
            response.message = str(error)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = EnvironmentalFieldServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except RuntimeError:
        if rclpy.ok():
            raise
    finally:
        try:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except KeyboardInterrupt:
            pass
