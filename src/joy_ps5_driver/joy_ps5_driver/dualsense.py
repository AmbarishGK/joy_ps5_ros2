"""
Helpers for reading a PS5 DualSense controller through Linux evdev.

These functions do not need ROS or a controller, so they can be unit tested.
"""

import math
import re

# Linux event codes used by the hid-playstation driver.
ABS_X, ABS_Y, ABS_Z, ABS_RX, ABS_RY, ABS_RZ = range(6)
ACCEL_CODES = (ABS_X, ABS_Y, ABS_Z)
GYRO_CODES = (ABS_RX, ABS_RY, ABS_RZ)

# Fallback scales from the hid-playstation driver, used when the device does
# not report a resolution: 8192 counts per g and 1024 counts per degree/s.
DEFAULT_ACCEL_RES_PER_G = 8192
DEFAULT_GYRO_RES_PER_DEG_S = 1024
STANDARD_GRAVITY = 9.80665

# The kernel names the extra input devices after the controller, for example
# "DualSense Wireless Controller Motion Sensors" over Bluetooth, or
# "Sony Interactive Entertainment DualSense Wireless Controller Touchpad"
# over USB. "DualSense Edge" controllers follow the same pattern.
MOTION_NAME_PATTERN = r'DualSense.*Motion Sensors'
TOUCHPAD_NAME_PATTERN = r'DualSense.*Touchpad'


def find_device_path(devices, pattern):
    """
    Return the path of the first device whose name matches a pattern.

    :param devices: iterable of (path, name) pairs
    :param pattern: regular expression, searched in each name
    :return: the matching path, or None
    """
    regex = re.compile(pattern)
    for path, name in devices:
        if regex.search(name):
            return path
    return None


def accel_to_mps2(value, resolution=0):
    """Convert a raw accelerometer value to metres per second squared."""
    res = resolution if resolution > 0 else DEFAULT_ACCEL_RES_PER_G
    return value / res * STANDARD_GRAVITY


def gyro_to_radps(value, resolution=0):
    """Convert a raw gyroscope value to radians per second."""
    res = resolution if resolution > 0 else DEFAULT_GYRO_RES_PER_DEG_S
    return math.radians(value / res)


def normalize(value, minimum, maximum):
    """Scale a raw axis value to the range 0.0 to 1.0."""
    if maximum <= minimum:
        return 0.0
    scaled = (value - minimum) / (maximum - minimum)
    return min(1.0, max(0.0, scaled))


def clamp_tracking_id(value):
    """
    Map a multi-touch tracking id to the uint32 range of the message.

    The kernel sends -1 when the finger is lifted, which becomes 0 here.
    """
    return max(0, min(0xFFFFFFFF, value))
