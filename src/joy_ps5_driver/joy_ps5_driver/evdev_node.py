"""A ROS 2 node base class that reads one evdev input device in a thread."""

import select
import threading

from evdev import InputDevice, list_devices
from joy_ps5_driver.dualsense import find_device_path
from rclpy.node import Node


def open_matching_device(pattern):
    """Open the first readable input device whose name matches a pattern."""
    devices = []
    for path in list_devices():
        try:
            device = InputDevice(path)
        except OSError:
            continue
        devices.append((path, device.name))
        device.close()
    path = find_device_path(devices, pattern)
    return InputDevice(path) if path else None


class EvdevNode(Node):
    """
    Base node that reads input events in a background thread.

    Reading in a thread keeps the ROS executor free, so the node still
    answers parameter and lifecycle calls and stops cleanly on Ctrl+C.
    Subclasses implement handle_event().
    """

    def __init__(self, node_name, default_pattern):
        super().__init__(node_name)
        self.declare_parameter('device_name_pattern', default_pattern)
        pattern = self.get_parameter('device_name_pattern').value
        self.device = open_matching_device(pattern)
        if self.device is None:
            self.get_logger().error(
                f'No input device matches "{pattern}". Is the controller '
                'connected, and can this user read /dev/input/event*?')
            return
        self.get_logger().info(f'Listening to device: {self.device.name}')
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._read_loop, daemon=True)

    def start(self):
        """Start reading events."""
        if self.device is not None:
            self._thread.start()

    def _read_loop(self):
        try:
            while not self._stop.is_set():
                ready, _, _ = select.select([self.device.fd], [], [], 0.5)
                if not ready:
                    continue
                for event in self.device.read():
                    self.handle_event(event)
        except OSError as error:
            # Raised when the controller is unplugged or Bluetooth drops.
            if not self._stop.is_set():
                self.get_logger().error(f'Lost the input device: {error}')

    def handle_event(self, event):
        """Handle one evdev event. Subclasses override this."""
        raise NotImplementedError

    def destroy_node(self):
        """Stop the reader thread and close the device."""
        if self.device is not None:
            self._stop.set()
            if self._thread.is_alive():
                self._thread.join(timeout=1.0)
            self.device.close()
        super().destroy_node()
