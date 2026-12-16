# Joystick Control for PS5

[![Build and test](https://github.com/AmbarishGK/joy_ps5_ros2/actions/workflows/build.yml/badge.svg)](https://github.com/AmbarishGK/joy_ps5_ros2/actions/workflows/build.yml)

## Overview

This project provides joystick control functionality for the PS5 DualSense controller. It integrates motion sensors, touchpad input, and standard joystick controls. Additionally, it leverages the `joy` node for handling general controller inputs. The data from these inputs are published on separate topics as well as combined into a single topic for convenience.

## Features

- **Motion Sensors**: Captures accelerometer and gyroscope data.
- **Touchpad Input**: Processes and publishes touchpad interactions.
- **Joystick Controls**: Handles standard joystick inputs.
- **Combined Data**: Publishes all data in a unified format.

## Published Topics

1. **`motion_data`** (`joy_ps5_interfaces/Motion`): acceleration in m/s² and angular velocity in rad/s.
2. **`touchpad_data`** (`joy_ps5_interfaces/Touchpad`): finger position (normalized from 0.0 to 1.0), touch state and the touchpad click.
3. **`joy`** (`sensor_msgs/Joy`): standard joystick inputs, published by the `joy` package's `joy_node`.
4. **`dual_sense_ext_topic`** (`joy_ps5_interfaces/DualSenseExt`): motion, touchpad, and joystick data combined in one message.

## Prerequisites

- ROS 2 Humble
- DualSense controller (PS5)
- `joy` package (`sudo apt install ros-humble-joy`)
- Python `evdev` (`sudo apt install python3-evdev`)
- Read access to `/dev/input/event*`. On most Linux systems, add your user to the `input` group and log in again: `sudo usermod -aG input $USER`

## Installation

1. Clone the repository:
   ```bash
   git clone https://github.com/AmbarishGK/joy_ps5_ros2.git
   cd joy_ps5_ros2
   ```
2. Build the package:
   ```bash
   colcon build
   ```
3. Source the setup file:
   ```bash
   source install/setup.bash
   ```

## Usage

1. Connect the DualSense controller to your system via Bluetooth or USB.
2. Start all four nodes with the launch file:
   ```bash
   ros2 launch joy_ps5_driver dualsense.launch.py
   ```
   If you have more than one game controller, pick the one for `joy_node` with `joy_device_id:=1`.
   To run one node at a time instead, use `ros2 run joy joy_node` or `ros2 run joy_ps5_driver motion` (also `touchpad` and `combined`).
3. Echo the topics to view data:
   ```bash
   ros2 topic echo /motion_data
   ros2 topic echo /touchpad_data
   ros2 topic echo /joy
   ros2 topic echo /dual_sense_ext_topic
   ```

## Node Details

- **Motion Sensor Publisher** (`motion`): reads the controller's motion sensor device and publishes one message per sensor report. It uses the scale the kernel reports for the device, so readings are in m/s² and rad/s.
- **Touchpad Publisher** (`touchpad`): reads the touchpad device and publishes one message per report.
- **Joystick inputs**: come from the `joy` package's `joy_node`.
- **Combined Publisher** (`combined`): publishes the newest joystick, motion and touchpad messages together, at 10 Hz by default, once all three have arrived.

The motion and touchpad nodes find their device by name, so they work over USB or Bluetooth and with the DualSense Edge. If a node cannot find or open the device, it logs an error that says so and exits.

### Parameters

| Node | Parameter | Default | Meaning |
| --- | --- | --- | --- |
| `motion` | `device_name_pattern` | `DualSense.*Motion Sensors` | Regular expression for the input device name |
| `motion` | `frame_id` | `dualsense_imu` | Frame in the message header |
| `touchpad` | `device_name_pattern` | `DualSense.*Touchpad` | Regular expression for the input device name |
| `touchpad` | `frame_id` | `dualsense_touchpad` | Frame in the message header |
| `combined` | `frame_id` | `dualsense` | Frame in the message header |
| `combined` | `publish_rate_hz` | `10.0` | How often the combined message is published |

Example: `ros2 run joy_ps5_driver motion --ros-args -p frame_id:=imu_link`

To see every published message in the console, run a node with `--ros-args --log-level debug`.

## Tests

```bash
colcon test --packages-select joy_ps5_driver
colcon test-result --verbose
```

The unit tests in `src/joy_ps5_driver/test/test_dualsense.py` check the unit conversions and device matching without a controller. GitHub Actions builds the workspace and runs all tests on every push and pull request.

## Future Work

- Add support for additional controller features.
- Improve the data processing pipeline for higher accuracy.
- Extend compatibility to other controller types.
- Add haptic force feedback

## Contributing

Contributions are welcome! Please fork the repository, create a feature branch, and submit a pull request. I am looking for more features, such as normalization of inputs from the joystick.

## License

The driver package is licensed under the Apache License 2.0. See [src/joy_ps5_driver/LICENSE](src/joy_ps5_driver/LICENSE).

