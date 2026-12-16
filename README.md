# Joystick Control for PS5

## Overview

This project provides joystick control functionality for the PS5 DualSense controller. It integrates motion sensors, touchpad input, and standard joystick controls. Additionally, it leverages the `joy` node for handling general controller inputs. The data from these inputs are published on separate topics as well as combined into a single topic for convenience.

## Features

- **Motion Sensors**: Captures accelerometer and gyroscope data.
- **Touchpad Input**: Processes and publishes touchpad interactions.
- **Joystick Controls**: Handles standard joystick inputs.
- **Combined Data**: Publishes all data in a unified format.

## Published Topics

1. **`motion_data`** (`joy_ps5_interfaces/Motion`): accelerometer and gyroscope readings.
2. **`touchpad_data`** (`joy_ps5_interfaces/Touchpad`): touchpad input data.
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
4. Run each node in its own terminal (source `install/setup.bash` in each one):
   ```bash
   ros2 run joy joy_node
   ros2 run joy_ps5_driver motion
   ros2 run joy_ps5_driver touchpad
   ros2 run joy_ps5_driver combined
   ```

## Usage

1. Connect the DualSense controller to your system via Bluetooth or USB.
2. Launch file still being prepared
<!-- 2. Run the launch file to start all nodes:
   ```bash
   ros2 launch <package_name> <launch_file>.launch.py -->
   <!-- ``` -->
3. Echo the topics to view data:
   ```bash
   ros2 topic echo /motion_data
   ros2 topic echo /touchpad_data
   ros2 topic echo /joy
   ros2 topic echo /dual_sense_ext_topic
   ```

## Node Details

- **Motion Sensor Publisher**: Captures and publishes accelerometer and gyroscope data.
- **Touchpad Publisher**: Processes and publishes touchpad interactions.
- **Joystick inputs**: come from the `joy` package's `joy_node`.
- **Combined Publisher**: Combines motion, touchpad, and joystick data into a single message.

## Future Work

- Add support for additional controller features.
- Improve the data processing pipeline for higher accuracy.
- Extend compatibility to other controller types.
- Add haptic force feedback

## Contributing

Contributions are welcome! Please fork the repository, create a feature branch, and submit a pull request. I am looking for more features, such as normalization of inputs from the joystick.

## License

The driver package is licensed under the Apache License 2.0. See [src/joy_ps5_driver/LICENSE](src/joy_ps5_driver/LICENSE).

