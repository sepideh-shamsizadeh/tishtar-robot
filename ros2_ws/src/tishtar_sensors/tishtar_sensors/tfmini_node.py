import serial
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Range


class TFminiNode(Node):

    def __init__(self):
        super().__init__("tfmini_node")

        self.declare_parameter("port", "/dev/ttyS0")
        self.declare_parameter("baudrate", 115200)
        self.declare_parameter("frame_id", "tfmini_link")

        # Provisional limits; verify the exact TFmini model.
        self.declare_parameter("min_range", 0.3)
        self.declare_parameter("max_range", 12.0)
        self.declare_parameter("field_of_view", 0.035)

        get = lambda name: self.get_parameter(name).value

        self.frame_id = str(get("frame_id"))
        self.min_range = float(get("min_range"))
        self.max_range = float(get("max_range"))
        self.fov = float(get("field_of_view"))

        self.serial = serial.Serial(
            port=str(get("port")),
            baudrate=int(get("baudrate")),
            timeout=0,
        )

        self.publisher = self.create_publisher(
            Range,
            "/sensors/tfmini/range",
            qos_profile_sensor_data,
        )

        self.buffer = bytearray()
        self.timer = self.create_timer(0.02, self.read_sensor)

        self.get_logger().info("TFmini publisher started")

    def read_sensor(self):
        data = self.serial.read(self.serial.in_waiting or 1)
        self.buffer.extend(data)

        # Prevent unbounded accumulation.
        if len(self.buffer) > 4096:
            del self.buffer[:-9]

        while len(self.buffer) >= 9:

            if self.buffer[:2] != b"\x59\x59":
                del self.buffer[0]
                continue

            frame = self.buffer[:9]

            checksum = sum(frame[:8]) & 0xFF

            if checksum != frame[8]:
                del self.buffer[0]
                continue

            del self.buffer[:9]

            distance_cm = int.from_bytes(
                frame[2:4], "little"
            )

            distance_m = distance_cm / 100.0

            if not self.min_range <= distance_m <= self.max_range:
                continue

            msg = Range()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.frame_id

            msg.radiation_type = Range.INFRARED
            msg.field_of_view = self.fov
            msg.min_range = self.min_range
            msg.max_range = self.max_range
            msg.range = distance_m

            self.publisher.publish(msg)

    def destroy_node(self):
        self.serial.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None

    try:
        node = TFminiNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()