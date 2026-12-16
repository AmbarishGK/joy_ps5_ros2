"""Run the motion and touchpad nodes on fake input events (needs ROS 2)."""

from collections import namedtuple

from evdev import ecodes
import pytest
import rclpy

AbsInfo = namedtuple('AbsInfo', 'value min max fuzz flat resolution')
Event = namedtuple('Event', 'type code value')
SYNC = Event(ecodes.EV_SYN, ecodes.SYN_REPORT, 0)


class FakeDevice:
    """Stand-in for evdev.InputDevice with fixed axis ranges."""

    name = 'DualSense Wireless Controller (fake)'
    fd = -1

    def __init__(self, absinfo):
        self._absinfo = absinfo

    def absinfo(self, code):
        return self._absinfo[code]

    def close(self):
        pass


@pytest.fixture
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def make_node(monkeypatch, node_class, device):
    from joy_ps5_driver import evdev_node
    monkeypatch.setattr(evdev_node, 'open_matching_device', lambda pattern: device)
    monkeypatch.setattr(evdev_node.EvdevNode, 'start', lambda self: None)
    node = node_class()
    sent = []
    node.publisher.publish = sent.append
    return node, sent


def test_motion_publishes_si_units(ros, monkeypatch):
    from joy_ps5_driver.motion_publisher import MotionSensorPublisher
    info = {code: AbsInfo(0, -32768, 32767, 0, 0, 8192) for code in range(3)}
    info.update({code: AbsInfo(0, -32768, 32767, 0, 0, 1024) for code in range(3, 6)})
    node, sent = make_node(monkeypatch, MotionSensorPublisher, FakeDevice(info))
    try:
        node.handle_event(Event(ecodes.EV_ABS, ecodes.ABS_Z, 8192))
        node.handle_event(Event(ecodes.EV_ABS, ecodes.ABS_RX, 1024 * 180))
        assert sent == []
        node.handle_event(SYNC)
        assert len(sent) == 1
        msg = sent[0]
        assert msg.accel_z == pytest.approx(9.80665, rel=1e-5)
        assert msg.gyro_x == pytest.approx(3.14159, rel=1e-5)
        assert msg.header.frame_id == 'dualsense_imu'
    finally:
        node.destroy_node()


def test_touchpad_normalizes_and_tracks_buttons(ros, monkeypatch):
    from joy_ps5_driver.touchpad_publisher import TouchpadPublisher
    info = {
        ecodes.ABS_X: AbsInfo(0, 0, 1919, 0, 0, 0),
        ecodes.ABS_Y: AbsInfo(0, 0, 1079, 0, 0, 0),
        ecodes.ABS_MT_POSITION_X: AbsInfo(0, 0, 1919, 0, 0, 0),
        ecodes.ABS_MT_POSITION_Y: AbsInfo(0, 0, 1079, 0, 0, 0),
    }
    node, sent = make_node(monkeypatch, TouchpadPublisher, FakeDevice(info))
    try:
        for event in [
            Event(ecodes.EV_ABS, ecodes.ABS_MT_TRACKING_ID, 7),
            Event(ecodes.EV_ABS, ecodes.ABS_X, 1919),
            Event(ecodes.EV_ABS, ecodes.ABS_Y, 0),
            Event(ecodes.EV_KEY, ecodes.BTN_TOUCH, 1),
            SYNC,
            Event(ecodes.EV_ABS, ecodes.ABS_MT_TRACKING_ID, -1),
            Event(ecodes.EV_KEY, ecodes.BTN_TOUCH, 0),
            SYNC,
        ]:
            node.handle_event(event)
        assert len(sent) == 2
        assert sent[-1].x == pytest.approx(1.0)
        assert sent[-1].y == pytest.approx(0.0)
        assert sent[-1].tracking_id == 0
        assert sent[-1].touch_detected is False
    finally:
        node.destroy_node()
