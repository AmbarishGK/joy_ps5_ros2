"""Unit tests for the DualSense helper functions."""

import math

from joy_ps5_driver.dualsense import (
    accel_to_mps2, clamp_tracking_id, find_device_path, gyro_to_radps,
    MOTION_NAME_PATTERN, normalize, STANDARD_GRAVITY, TOUCHPAD_NAME_PATTERN)
import pytest

DEVICES = [
    ('/dev/input/event3', 'Sony Interactive Entertainment DualSense Wireless Controller'),
    ('/dev/input/event4',
     'Sony Interactive Entertainment DualSense Wireless Controller Motion Sensors'),
    ('/dev/input/event5', 'Sony Interactive Entertainment DualSense Wireless Controller Touchpad'),
]


def test_finds_motion_device_over_usb():
    assert find_device_path(DEVICES, MOTION_NAME_PATTERN) == '/dev/input/event4'


def test_finds_touchpad_device_over_usb():
    assert find_device_path(DEVICES, TOUCHPAD_NAME_PATTERN) == '/dev/input/event5'


def test_finds_devices_over_bluetooth_and_edge():
    devices = [
        ('/dev/input/event7', 'DualSense Wireless Controller Motion Sensors'),
        ('/dev/input/event9', 'DualSense Edge Wireless Controller Touchpad'),
    ]
    assert find_device_path(devices, MOTION_NAME_PATTERN) == '/dev/input/event7'
    assert find_device_path(devices, TOUCHPAD_NAME_PATTERN) == '/dev/input/event9'


def test_returns_none_when_no_device_matches():
    assert find_device_path([('/dev/input/event0', 'AT keyboard')], MOTION_NAME_PATTERN) is None


def test_one_g_is_standard_gravity():
    assert accel_to_mps2(8192) == pytest.approx(STANDARD_GRAVITY)


def test_accel_uses_device_resolution():
    assert accel_to_mps2(-1000, resolution=1000) == pytest.approx(-STANDARD_GRAVITY)


def test_gyro_converts_degrees_to_radians():
    assert gyro_to_radps(1024 * 90) == pytest.approx(math.pi / 2)
    assert gyro_to_radps(180, resolution=1) == pytest.approx(math.pi)


@pytest.mark.parametrize('value, expected', [(0, 0.0), (960, 0.5), (1920, 1.0), (-5, 0.0),
                                             (5000, 1.0)])
def test_normalize_clamps_to_unit_range(value, expected):
    assert normalize(value, 0, 1920) == pytest.approx(expected)


def test_normalize_handles_empty_range():
    assert normalize(10, 5, 5) == 0.0


def test_lifted_finger_tracking_id_is_zero():
    assert clamp_tracking_id(-1) == 0
    assert clamp_tracking_id(42) == 42
    assert clamp_tracking_id(2 ** 40) == 0xFFFFFFFF
