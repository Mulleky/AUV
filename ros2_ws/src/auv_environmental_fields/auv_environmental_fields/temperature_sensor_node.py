import rclpy
from auv_environmental_interfaces.msg import TemperatureSample
from auv_environmental_interfaces.srv import QueryTemperature
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from rclpy.node import Node


def rotate_vector_by_quaternion(vector, quaternion):
    x, y, z = vector
    qx, qy, qz, qw = quaternion
    # Unit-quaternion rotation in expanded form.
    tx = 2.0 * (qy * z - qz * y)
    ty = 2.0 * (qz * x - qx * z)
    tz = 2.0 * (qx * y - qy * x)
    return (
        x + qw * tx + (qy * tz - qz * ty),
        y + qw * ty + (qz * tx - qx * tz),
        z + qw * tz + (qx * ty - qy * tx),
    )


class TemperatureSensor(Node):
    def __init__(self):
        super().__init__("temperature_sensor")
        self.declare_parameter("odometry_topic", "/model/uuv_bluerov2_heavy_0/odometry")
        self.declare_parameter("sample_topic", "/auv/environment/temperature_sample")
        self.declare_parameter("update_rate", 1.0)
        self.declare_parameter("pose_timeout", 2.0)
        self.declare_parameter("probe_offset", [0.30, 0.0, 0.0])
        self.offset = tuple(float(v) for v in self.get_parameter("probe_offset").value)
        self.pose_timeout = float(self.get_parameter("pose_timeout").value)
        self.latest_odometry = None
        self.query_pending = False
        self.client = self.create_client(QueryTemperature, "/environment/query_temperature")
        self.publisher = self.create_publisher(
            TemperatureSample, self.get_parameter("sample_topic").value, 10
        )
        self.subscription = self.create_subscription(
            Odometry, self.get_parameter("odometry_topic").value, self.on_odometry, 10
        )
        rate = float(self.get_parameter("update_rate").value)
        self.timer = self.create_timer(1.0 / rate, self.sample)

    def on_odometry(self, message):
        self.latest_odometry = message

    def probe_position(self):
        pose = self.latest_odometry.pose.pose
        q = pose.orientation
        offset = rotate_vector_by_quaternion(self.offset, (q.x, q.y, q.z, q.w))
        return Point(
            x=pose.position.x + offset[0],
            y=pose.position.y + offset[1],
            z=pose.position.z + offset[2],
        )

    def publish_invalid(self, position=None):
        sample = TemperatureSample()
        sample.header.stamp = self.get_clock().now().to_msg()
        sample.header.frame_id = "world"
        sample.position = position or Point()
        sample.temperature = float("nan")
        sample.valid = False
        self.publisher.publish(sample)

    def sample(self):
        if self.query_pending:
            return
        if self.latest_odometry is None:
            self.publish_invalid()
            return
        stamp = self.latest_odometry.header.stamp
        pose_time = rclpy.time.Time.from_msg(stamp)
        if stamp.sec != 0 or stamp.nanosec != 0:
            age = (self.get_clock().now() - pose_time).nanoseconds * 1e-9
            if age > self.pose_timeout:
                self.publish_invalid(self.probe_position())
                return
        position = self.probe_position()
        if not self.client.service_is_ready():
            self.publish_invalid(position)
            return
        request = QueryTemperature.Request()
        request.position = position
        self.query_pending = True
        future = self.client.call_async(request)
        future.add_done_callback(lambda completed: self.on_response(completed, position))

    def on_response(self, future, position):
        self.query_pending = False
        sample = TemperatureSample()
        sample.header.stamp = self.get_clock().now().to_msg()
        sample.header.frame_id = "world"
        sample.position = position
        try:
            response = future.result()
            sample.valid = response.valid
            sample.temperature = response.temperature if response.valid else float("nan")
        except Exception as error:  # rclpy futures surface transport errors here
            self.get_logger().warning(f"Temperature query failed: {error}")
            sample.valid = False
            sample.temperature = float("nan")
        self.publisher.publish(sample)


def main(args=None):
    rclpy.init(args=args)
    node = TemperatureSensor()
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
