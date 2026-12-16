"""Publish DualSense touchpad input as a Touchpad message."""

from evdev import ecodes
from joy_ps5_driver.dualsense import (
    clamp_tracking_id, normalize, TOUCHPAD_NAME_PATTERN)
from joy_ps5_driver.evdev_node import EvdevNode
from joy_ps5_interfaces.msg import Touchpad
import rclpy

AXIS_FIELDS = {
    ecodes.ABS_X: 'x',
    ecodes.ABS_Y: 'y',
    ecodes.ABS_MT_POSITION_X: 'mt_x',
    ecodes.ABS_MT_POSITION_Y: 'mt_y',
}
KEY_FIELDS = {
    ecodes.BTN_TOUCH: 'touch_detected',
    ecodes.BTN_TOOL_DOUBLETAP: 'double_tap_detected',
    ecodes.BTN_LEFT: 'left_button_pressed',
    ecodes.BTN_TOOL_FINGER: 'finger_tool_detected',
}


class TouchpadPublisher(EvdevNode):
    """Read the touchpad device and publish on touchpad_data."""

    def __init__(self):
        super().__init__('touchpad_publisher', TOUCHPAD_NAME_PATTERN)
        self.declare_parameter('frame_id', 'dualsense_touchpad')
        self.frame_id = self.get_parameter('frame_id').value
        self.publisher = self.create_publisher(Touchpad, 'touchpad_data', 10)
        self.msg = Touchpad()
        self.ranges = {}
        if self.device is not None:
            for code in AXIS_FIELDS:
                info = self.device.absinfo(code)
                self.ranges[code] = (info.min, info.max)
        self.start()

    def handle_event(self, event):
        """Update the message from one event and publish on each sync."""
        if event.type == ecodes.EV_ABS:
            if event.code in self.ranges:
                value = normalize(event.value, *self.ranges[event.code])
                setattr(self.msg, AXIS_FIELDS[event.code], value)
            elif event.code == ecodes.ABS_MT_TRACKING_ID:
                self.msg.tracking_id = clamp_tracking_id(event.value)
        elif event.type == ecodes.EV_KEY and event.code in KEY_FIELDS:
            setattr(self.msg, KEY_FIELDS[event.code], event.value == 1)
        elif event.type == ecodes.EV_SYN and event.code == ecodes.SYN_REPORT:
            self.publish_data()

    def publish_data(self):
        """Publish the latest touchpad state."""
        self.msg.header.stamp = self.get_clock().now().to_msg()
        self.msg.header.frame_id = self.frame_id
        self.publisher.publish(self.msg)
        self.get_logger().debug(f'Published: {self.msg}')


def main(args=None):
    rclpy.init(args=args)
    node = TouchpadPublisher()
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
