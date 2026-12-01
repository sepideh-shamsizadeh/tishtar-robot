
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Range
import serial


class UltrasonicNode(Node):
    def __init__(self):
        super().__init__("ultrasonic_node")

        self.declare_parameter("port", "/dev/ttyACM0")
        self.declare_parameter("baudrate", 115200)
        self.declare_parameter("frame_id", "ultrasonic_link")
        self.declare_parameter("min_range", 0.20)
        self.declare_parameter("max_range", 4.50)
        self.declare_parameter("field_of_view", 0.5)
        self.declare_parameter("stale_timeout", 1.0)

        get = lambda name: self.get_parameter(name).value

        self.frame_id = str(get("frame_id"))
        self.min_range = float(get("min_range"))
        self.max_range = float(get("max_range"))
        self.field_of_view = float(get("field_of_view"))
        self.stale_timeout = float(get("stale_timeout"))

        if not 0 < self.min_range < self.max_range:
            raise ValueError("Invalid measurement range")

        if self.stale_timeout <= 0:
            raise ValueError("stale_timeout must be positive")

        self.serial = serial.Serial(
            port=str(get("port")),
            baudrate=int(get("baudrate")),
            timeout=0,
        )

        self.publisher = self.create_publisher(
            Range,
            "/sensors/ultrasonic/range",
            qos_profile_sensor_data,
        )

        self.buffer = bytearray()
        self.last_valid_time = time.monotonic()
        self.stale_reported = False

        self.timer = self.create_timer(
            0.02,
            self.read_serial,
        )

        self.get_logger().info(
            f"Ultrasonic telemetry reader started "
            f"on {self.serial.port}"
        )

    def process_line(self, line):
        if line.startswith("US_ERROR:"):
            self.get_logger().warning(line)
            return

        if not line.startswith("TEL,"):
            return

        fields = line.split(",")

        # Current STM32 telemetry protocol has 11 fields.
        if len(fields) != 11:
            self.get_logger().warning(
                "Malformed STM32 telemetry: incorrect field count"
            )
            return

        try:
            # TEL,<stm32_time_ms>,<distance_mm>,...
            timestamp_ms = int(fields[1])
            distance_mm = int(fields[2])

            # Ensure all telemetry fields are integer values.
            for field in fields[3:]:
                int(field)

        except ValueError:
            self.get_logger().warning(
                "Malformed STM32 telemetry: non-integer field"
            )
            return

        if timestamp_ms < 0:
            return

        # -1 indicates an invalid ultrasonic measurement.
        # Do not publish it as a valid distance.
        if distance_mm < 0:
            return

        distance_m = distance_mm / 1000.0

        # Reject values outside the configured valid range.
        if not self.min_range <= distance_m <= self.max_range:
            self.get_logger().warning(
                f"Distance outside configured range: "
                f"{distance_m:.3f} m"
            )
            return

        msg = Range()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id

        msg.radiation_type = Range.ULTRASOUND
        msg.field_of_view = self.field_of_view
        msg.min_range = self.min_range
        msg.max_range = self.max_range
        msg.range = distance_m

        self.publisher.publish(msg)

        self.last_valid_time = time.monotonic()
        self.stale_reported = False

    def read_serial(self):
        try:
            available = self.serial.in_waiting

            if available:
                chunk = self.serial.read(
                    min(available, 4096)
                )
                self.buffer.extend(chunk)

                # Avoid unbounded growth if serial data
                # becomes corrupted or loses delimiters.
                if len(self.buffer) > 16384:
                    self.buffer.clear()
                    self.get_logger().warning(
                        "Serial input buffer overflow"
                    )

                while b"\n" in self.buffer:
                    raw_line, _, remainder = (
                        self.buffer.partition(b"\n")
                    )
                    self.buffer = bytearray(remainder)

                    line = raw_line.decode(
                        "ascii", errors="replace"
                    ).strip()

                    self.process_line(line)

            age = time.monotonic() - self.last_valid_time

            if age > self.stale_timeout and not self.stale_reported:
                self.get_logger().warning(
                    f"No valid ultrasonic measurement "
                    f"for {age:.1f} seconds"
                )
                self.stale_reported = True

        except (OSError, serial.SerialException) as exc:
            self.get_logger().error(
                f"STM32 serial communication failed: {exc}"
            )
            self.timer.cancel()

    def destroy_node(self):
        if self.serial.is_open:
            self.serial.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None

    try:
        node = UltrasonicNode()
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
