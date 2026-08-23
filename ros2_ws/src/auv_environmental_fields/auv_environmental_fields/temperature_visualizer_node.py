from collections import deque
from pathlib import Path
import struct

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from auv_environmental_interfaces.msg import TemperatureSample
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import ColorRGBA
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker

from .field_storage import load_temperature_field


def temperature_color(value, minimum, maximum, alpha=1.0):
    ratio = 0.5 if maximum <= minimum else np.clip((value - minimum) / (maximum - minimum), 0.0, 1.0)
    # Blue -> cyan -> yellow -> red, deliberately independent of matplotlib.
    r = float(np.clip(1.5 - abs(4.0 * ratio - 3.0), 0.0, 1.0))
    g = float(np.clip(1.5 - abs(4.0 * ratio - 2.0), 0.0, 1.0))
    b = float(np.clip(1.5 - abs(4.0 * ratio - 1.0), 0.0, 1.0))
    return r, g, b, float(alpha)


def rgb_float(r, g, b):
    packed = (int(255 * r) << 16) | (int(255 * g) << 8) | int(255 * b)
    return struct.unpack("f", struct.pack("I", packed))[0]


class TemperatureVisualizer(Node):
    def __init__(self):
        super().__init__("temperature_visualizer")
        share = Path(get_package_share_directory("auv_environmental_fields"))
        self.declare_parameter("config_path", str(share / "config" / "environmental_fields.yaml"))
        self.declare_parameter("data_root", "")
        self.declare_parameter("seed", -1)
        self.declare_parameter("generate_if_missing", False)
        self.declare_parameter("frame_id", "world")
        self.declare_parameter("odometry_topic", "/model/uuv_bluerov2_heavy_0/odometry")
        self.declare_parameter("sample_topic", "/auv/environment/temperature_sample")
        self.declare_parameter("probe_offset", [0.30, 0.0, 0.0])
        self.declare_parameter("cloud_stride_xy", 5)
        self.declare_parameter("cloud_stride_z", 2)
        self.declare_parameter("trail_length", 1000)
        seed_value = int(self.get_parameter("seed").value)
        self.field, _ = load_temperature_field(
            self.get_parameter("config_path").value,
            self.get_parameter("data_root").value or None,
            None if seed_value < 0 else seed_value,
            bool(self.get_parameter("generate_if_missing").value),
        )
        self.frame_id = self.get_parameter("frame_id").value
        self.minimum = float(np.min(self.field.values))
        self.maximum = float(np.max(self.field.values))
        self.samples = deque(maxlen=int(self.get_parameter("trail_length").value))
        latched = QoSProfile(depth=1)
        latched.reliability = ReliabilityPolicy.RELIABLE
        latched.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.cloud_publisher = self.create_publisher(
            PointCloud2, "/environment/temperature_ground_truth", latched
        )
        self.marker_publisher = self.create_publisher(
            Marker, "/environment/temperature_markers", 10
        )
        self.trail_publisher = self.create_publisher(
            PointCloud2, "/auv/environment/temperature_trail", 10
        )
        self.create_subscription(
            TemperatureSample, self.get_parameter("sample_topic").value,
            self.on_sample, 10
        )
        self.create_subscription(
            Odometry, self.get_parameter("odometry_topic").value,
            self.on_odometry, 10
        )
        self.tf_broadcaster = TransformBroadcaster(self)
        self.probe_offset = tuple(
            float(value) for value in self.get_parameter("probe_offset").value
        )
        self.cloud_sent = False
        self.latest_odometry = None
        self.latest_sample = None
        self.create_timer(0.5, self.publish_markers)
        self.create_timer(1.0, self.publish_cloud_once)

    def publish_cloud_once(self):
        if self.cloud_sent:
            return
        sx = max(1, int(self.get_parameter("cloud_stride_xy").value))
        sz = max(1, int(self.get_parameter("cloud_stride_z").value))
        x = self.field.x_values[::sx]
        y = self.field.y_values[::sx]
        z = self.field.z_values[::sz]
        values = self.field.values[::sx, ::sx, ::sz]
        floor = self.field.terrain_surface.heights[::sx, ::sx]
        grid_x, grid_y, grid_z = np.meshgrid(x, y, z, indexing="ij")
        valid = grid_z >= floor[:, :, None]
        xyz = np.column_stack((grid_x[valid], grid_y[valid], grid_z[valid])).astype(np.float32)
        temperatures = values[valid]
        records = np.empty(len(xyz), dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("rgb", "<f4")])
        records["x"], records["y"], records["z"] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
        records["rgb"] = [rgb_float(*temperature_color(v, self.minimum, self.maximum)[:3]) for v in temperatures]
        cloud = PointCloud2()
        cloud.header.stamp = self.get_clock().now().to_msg()
        cloud.header.frame_id = self.frame_id
        cloud.height, cloud.width = 1, len(records)
        cloud.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="rgb", offset=12, datatype=PointField.FLOAT32, count=1),
        ]
        cloud.is_bigendian = False
        cloud.point_step = records.dtype.itemsize
        cloud.row_step = cloud.point_step * cloud.width
        cloud.is_dense = True
        cloud.data = records.tobytes()
        self.cloud_publisher.publish(cloud)
        self.cloud_sent = True
        self.get_logger().info(f"Published {cloud.width} terrain-masked temperature points")

    def on_sample(self, sample):
        self.latest_sample = sample
        if sample.valid and np.isfinite(sample.temperature):
            self.samples.append(sample)

    def on_odometry(self, odometry):
        self.latest_odometry = odometry
        transform = TransformStamped()
        transform.header = odometry.header
        transform.header.frame_id = self.frame_id
        transform.child_frame_id = "base_link"
        transform.transform.translation.x = odometry.pose.pose.position.x
        transform.transform.translation.y = odometry.pose.pose.position.y
        transform.transform.translation.z = odometry.pose.pose.position.z
        transform.transform.rotation = odometry.pose.pose.orientation
        probe_transform = TransformStamped()
        probe_transform.header.stamp = odometry.header.stamp
        probe_transform.header.frame_id = "base_link"
        probe_transform.child_frame_id = "temperature_probe_link"
        probe_transform.transform.translation.x = self.probe_offset[0]
        probe_transform.transform.translation.y = self.probe_offset[1]
        probe_transform.transform.translation.z = self.probe_offset[2]
        probe_transform.transform.rotation.w = 1.0
        self.tf_broadcaster.sendTransform([transform, probe_transform])

    def publish_trail(self, now):
        if not self.samples:
            return
        records = np.empty(
            len(self.samples),
            dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("rgb", "<f4")],
        )
        for index, sample in enumerate(self.samples):
            records[index]["x"] = sample.position.x
            records[index]["y"] = sample.position.y
            records[index]["z"] = sample.position.z
            records[index]["rgb"] = rgb_float(
                *temperature_color(sample.temperature, self.minimum, self.maximum)[:3]
            )
        cloud = PointCloud2()
        cloud.header.stamp = now
        cloud.header.frame_id = self.frame_id
        cloud.height, cloud.width = 1, len(records)
        cloud.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="rgb", offset=12, datatype=PointField.FLOAT32, count=1),
        ]
        cloud.is_bigendian = False
        cloud.point_step = records.dtype.itemsize
        cloud.row_step = cloud.point_step * cloud.width
        cloud.is_dense = True
        cloud.data = records.tobytes()
        self.trail_publisher.publish(cloud)

    def publish_markers(self):
        now = self.get_clock().now().to_msg()
        self.publish_trail(now)
        trail = Marker()
        trail.header.stamp, trail.header.frame_id = now, self.frame_id
        trail.ns, trail.id, trail.type, trail.action = "temperature_trail", 0, Marker.POINTS, Marker.ADD
        trail.scale.x = trail.scale.y = 0.35
        for sample in self.samples:
            trail.points.append(sample.position)
            color = temperature_color(sample.temperature, self.minimum, self.maximum)
            trail.colors.append(ColorRGBA(r=color[0], g=color[1], b=color[2], a=1.0))
        self.marker_publisher.publish(trail)

        if self.latest_odometry is not None:
            vehicle = Marker()
            vehicle.header.stamp, vehicle.header.frame_id = now, self.frame_id
            vehicle.ns, vehicle.id, vehicle.type, vehicle.action = "auv", 0, Marker.CUBE, Marker.ADD
            vehicle.pose = self.latest_odometry.pose.pose
            vehicle.scale.x, vehicle.scale.y, vehicle.scale.z = 0.50, 0.25, 0.12
            vehicle.color.r, vehicle.color.g, vehicle.color.b, vehicle.color.a = 0.75, 0.75, 0.78, 1.0
            self.marker_publisher.publish(vehicle)
        if self.latest_sample is not None:
            probe = Marker()
            probe.header.stamp, probe.header.frame_id = now, self.frame_id
            probe.ns, probe.id, probe.type, probe.action = "probe", 0, Marker.SPHERE, Marker.ADD
            probe.pose.position = self.latest_sample.position
            probe.pose.orientation.w = 1.0
            probe.scale.x = probe.scale.y = probe.scale.z = 0.12
            probe.color.r, probe.color.g, probe.color.b, probe.color.a = 1.0, 1.0, 1.0, 1.0
            self.marker_publisher.publish(probe)


def main(args=None):
    rclpy.init(args=args)
    node = TemperatureVisualizer()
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
