"""Combine joystick, motion and touchpad data into one DualSenseExt message."""

from joy_ps5_interfaces.msg import DualSenseExt, Motion, Touchpad
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy


class DualSenseAggregator(Node):
    """Publish the newest joy, motion and touchpad messages together."""

    def __init__(self):
        super().__init__('dual_sense_aggregator')
        self.declare_parameter('frame_id', 'dualsense')
        self.declare_parameter('publish_rate_hz', 10.0)
        self.frame_id = self.get_parameter('frame_id').value
        rate = self.get_parameter('publish_rate_hz').value

        self.publisher_ = self.create_publisher(DualSenseExt, 'dual_sense_ext_topic', 10)
        self.create_subscription(Joy, 'joy', self.joy_callback, 10)
        self.create_subscription(Motion, 'motion_data', self.motion_callback, 10)
        self.create_subscription(Touchpad, 'touchpad_data', self.touchpad_callback, 10)
        self.timer = self.create_timer(1.0 / rate, self.publish_combined_message)

        self.joy_data = None
        self.motion_data = None
        self.touchpad_data = None

    def joy_callback(self, msg):
        """Store the newest Joy message."""
        self.joy_data = msg

    def motion_callback(self, msg):
        """Store the newest Motion message."""
        self.motion_data = msg

    def touchpad_callback(self, msg):
        """Store the newest Touchpad message."""
        self.touchpad_data = msg

    def publish_combined_message(self):
        """Publish once all three inputs have been received."""
        if None in (self.joy_data, self.motion_data, self.touchpad_data):
            return
        msg = DualSenseExt()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.joy_data = self.joy_data
        msg.motion_data = self.motion_data
        msg.touch_data = self.touchpad_data
        self.publisher_.publish(msg)
        self.get_logger().debug(f'Published: {msg}')


def main(args=None):
    rclpy.init(args=args)
    node = DualSenseAggregator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
