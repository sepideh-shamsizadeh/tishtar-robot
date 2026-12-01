
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, MagneticField
from smbus2 import SMBus


class IMUNode(Node):
    IMU_ADDR = 0x69
    MAG_ADDR = 0x0C

    GRAVITY = 9.80665
    ACCEL_LSB_PER_G = 16384.0       # ±2g
    GYRO_LSB_PER_DPS = 131.0        # ±250 degrees/s
    MAG_TESLA_PER_LSB = 0.15e-6     # AK09916

    def __init__(self):
        super().__init__("imu_node")

        self.declare_parameter("frame_id", "imu_link")
        self.declare_parameter("publish_rate", 50.0)
        self.declare_parameter("mag_publish_rate", 10.0)
        self.declare_parameter("i2c_bus", 1)
        self.declare_parameter("i2c_address", self.IMU_ADDR)

        get = lambda name: self.get_parameter(name).value

        self.frame_id = str(get("frame_id"))
        self.imu_rate = float(get("publish_rate"))
        self.mag_rate = float(get("mag_publish_rate"))
        self.imu_addr = int(get("i2c_address"))

        if self.imu_rate <= 0 or self.mag_rate <= 0:
            raise ValueError("Publishing rates must be positive")

        self.bus = SMBus(int(get("i2c_bus")))
        self.mag_initialized = False

        try:
            self.initialize_imu()
            self.initialize_magnetometer()
        except Exception:
            self.shutdown_hardware()
            raise

        self.imu_publisher = self.create_publisher(
            Imu,
            "/imu/data_raw",
            qos_profile_sensor_data,
        )

        self.mag_publisher = self.create_publisher(
            MagneticField,
            "/imu/mag",
            qos_profile_sensor_data,
        )

        self.imu_timer = self.create_timer(
            1.0 / self.imu_rate,
            self.publish_imu,
        )

        self.mag_timer = self.create_timer(
            1.0 / self.mag_rate,
            self.publish_magnetometer,
        )

        self.get_logger().info(
            "ICM-20948 initialized: accel/gyro and magnetometer"
        )

    # -------------------------------
    # Low-level helpers
    # -------------------------------

    def select_bank(self, bank):
        self.bus.write_byte_data(
            self.imu_addr, 0x7F, bank << 4
        )

    @staticmethod
    def signed16(high, low):
        value = (high << 8) | low
        return value - 65536 if value >= 32768 else value

    @staticmethod
    def signed16_le(low, high):
        value = low | (high << 8)
        return value - 65536 if value >= 32768 else value

    # -------------------------------
    # ICM-20948 initialization
    # -------------------------------

    def initialize_imu(self):
        self.select_bank(0)

        identity = self.bus.read_byte_data(
            self.imu_addr, 0x00
        )

        if identity != 0xEA:
            raise RuntimeError(
                f"Unexpected ICM-20948 ID: 0x{identity:02X}"
            )

        # Wake sensor, use automatic clock selection.
        self.bus.write_byte_data(
            self.imu_addr, 0x06, 0x01
        )
        time.sleep(0.1)

        # Enable accelerometer and gyroscope.
        self.bus.write_byte_data(
            self.imu_addr, 0x07, 0x00
        )

        # Explicitly configure sensor ranges.
        self.select_bank(2)

        # Gyro ±250 degrees/s
        self.bus.write_byte_data(
            self.imu_addr, 0x01, 0x00
        )

        # Accelerometer ±2g
        self.bus.write_byte_data(
            self.imu_addr, 0x14, 0x00
        )

        gyro_config = self.bus.read_byte_data(
            self.imu_addr, 0x01
        )
        accel_config = self.bus.read_byte_data(
            self.imu_addr, 0x14
        )

        if gyro_config != 0 or accel_config != 0:
            raise RuntimeError(
                "IMU full-scale configuration verification failed"
            )

        self.select_bank(0)
        time.sleep(0.1)

        self.get_logger().info(
            "ICM-20948 accelerometer and gyroscope ready"
        )

    # -------------------------------
    # AK09916 initialization
    # -------------------------------

    def initialize_magnetometer(self):
        self.select_bank(0)

        # Disable internal I2C master.
        self.bus.write_byte_data(
            self.imu_addr, 0x03, 0x00
        )

        # Enable auxiliary I2C bypass.
        self.bus.write_byte_data(
            self.imu_addr, 0x0F, 0x02
        )

        time.sleep(0.1)

        wia1 = self.bus.read_byte_data(
            self.MAG_ADDR, 0x00
        )
        wia2 = self.bus.read_byte_data(
            self.MAG_ADDR, 0x01
        )

        if (wia1, wia2) != (0x48, 0x09):
            raise RuntimeError(
                f"Unexpected AK09916 identity: "
                f"0x{wia1:02X}, 0x{wia2:02X}"
            )

        # Power down before changing operating mode.
        self.bus.write_byte_data(
            self.MAG_ADDR, 0x31, 0x00
        )
        time.sleep(0.02)

        # Continuous measurement mode, 10 Hz.
        self.bus.write_byte_data(
            self.MAG_ADDR, 0x31, 0x02
        )
        time.sleep(0.15)

        self.mag_initialized = True

        self.get_logger().info(
            "AK09916 magnetometer ready (10 Hz)"
        )

    # -------------------------------
    # Accelerometer + gyroscope
    # -------------------------------

    def publish_imu(self):
        try:
            data = self.bus.read_i2c_block_data(
                self.imu_addr, 0x2D, 12
            )

            values = [
                self.signed16(data[i], data[i + 1])
                for i in range(0, 12, 2)
            ]

            ax, ay, az, gx, gy, gz = values

            accel_scale = (
                self.GRAVITY / self.ACCEL_LSB_PER_G
            )

            gyro_scale = (
                math.pi /
                (180.0 * self.GYRO_LSB_PER_DPS)
            )

            msg = Imu()

            msg.header.stamp = (
                self.get_clock().now().to_msg()
            )
            msg.header.frame_id = self.frame_id

            # Orientation is NOT estimated.
            msg.orientation_covariance[0] = -1.0

            msg.linear_acceleration.x = ax * accel_scale
            msg.linear_acceleration.y = ay * accel_scale
            msg.linear_acceleration.z = az * accel_scale

            msg.angular_velocity.x = gx * gyro_scale
            msg.angular_velocity.y = gy * gyro_scale
            msg.angular_velocity.z = gz * gyro_scale

            # Covariances are not yet calibrated.
            self.imu_publisher.publish(msg)

        except OSError as exc:
            self.get_logger().error(
                f"IMU I2C read failed: {exc}"
            )

    # -------------------------------
    # Magnetometer
    # -------------------------------

    def publish_magnetometer(self):
        if not self.mag_initialized:
            return

        try:
            data = self.bus.read_i2c_block_data(
                self.MAG_ADDR, 0x10, 9
            )

            st1 = data[0]
            st2 = data[8]

            # Data must be ready and not overrun.
            if not (st1 & 0x01):
                return

            if st1 & 0x02:
                return

            # Reject magnetic overflow.
            if st2 & 0x08:
                self.get_logger().warning(
                    "Magnetometer overflow detected"
                )
                return

            x = self.signed16_le(
                data[1], data[2]
            )
            y = self.signed16_le(
                data[3], data[4]
            )
            z = self.signed16_le(
                data[5], data[6]
            )

            msg = MagneticField()

            msg.header.stamp = (
                self.get_clock().now().to_msg()
            )
            msg.header.frame_id = self.frame_id

            msg.magnetic_field.x = (
                x * self.MAG_TESLA_PER_LSB
            )
            msg.magnetic_field.y = (
                y * self.MAG_TESLA_PER_LSB
            )
            msg.magnetic_field.z = (
                z * self.MAG_TESLA_PER_LSB
            )

            # Covariance is unknown until calibration.
            self.mag_publisher.publish(msg)

        except OSError as exc:
            self.get_logger().error(
                f"Magnetometer I2C read failed: {exc}"
            )

    # -------------------------------
    # Shutdown
    # -------------------------------

    def shutdown_hardware(self):
        try:
            self.select_bank(0)

            # Disable magnetometer continuous measurement.
            if self.mag_initialized:
                self.bus.write_byte_data(
                    self.MAG_ADDR, 0x31, 0x00
                )

            # Disable bypass.
            self.bus.write_byte_data(
                self.imu_addr, 0x0F, 0x00
            )

        except OSError:
            pass
        finally:
            self.bus.close()

    def destroy_node(self):
        self.shutdown_hardware()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None

    try:
        node = IMUNode()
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
