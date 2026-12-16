"""Publish the DualSense accelerometer and gyroscope as a Motion message."""

from evdev import ecodes
from joy_ps5_driver.dualsense import (
    ACCEL_CODES, accel_to_mps2, GYRO_CODES, gyro_to_radps, MOTION_NAME_PATTERN)
from joy_ps5_driver.evdev_node import EvdevNode
from joy_ps5_interfaces.msg import Motion
import rclpy


class MotionSensorPublisher(EvdevNode):
    """Read the motion sensor device and publish on motion_data."""

    def __init__(self):
        super().__init__('motion_sensor_publisher', MOTION_NAME_PATTERN)
        self.declare_parameter('frame_id', 'dualsense_imu')
        self.frame_id = self.get_parameter('frame_id').value
        self.publisher = self.create_publisher(Motion, 'motion_data', 10)
        self.raw = [0] * 6
        self.resolution = [0] * 6
        if self.device is not None:
            for code in ACCEL_CODES + GYRO_CODES:
                self.resolution[code] = self.device.absinfo(code).resolution
        self.start()

    def handle_event(self, event):
        """Store axis values and publish once per sync event."""
        if event.type == ecodes.EV_ABS and event.code < 6:
            self.raw[event.code] = event.value
        elif event.type == ecodes.EV_SYN and event.code == ecodes.SYN_REPORT:
            self.publish_data()

    def publish_data(self):
        """Publish the latest values in m/s^2 and rad/s."""
        msg = Motion()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        accel = [accel_to_mps2(self.raw[c], self.resolution[c]) for c in ACCEL_CODES]
        gyro = [gyro_to_radps(self.raw[c], self.resolution[c]) for c in GYRO_CODES]
        msg.accel_x, msg.accel_y, msg.accel_z = accel
        msg.gyro_x, msg.gyro_y, msg.gyro_z = gyro
        self.publisher.publish(msg)
        self.get_logger().debug(f'Published: {msg}')


def main(args=None):
    rclpy.init(args=args)
    node = MotionSensorPublisher()
    try:
        if node.device is not None:
            rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
