"""Start the joystick, motion, touchpad and combined DualSense nodes."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    device_id = LaunchConfiguration('joy_device_id')
    return LaunchDescription([
        DeclareLaunchArgument(
            'joy_device_id', default_value='0',
            description='Joystick index for joy_node (0 is the first controller).'),
        Node(
            package='joy', executable='joy_node', name='joy_node',
            parameters=[{'device_id': device_id}]),
        Node(package='joy_ps5_driver', executable='motion', name='motion_sensor_publisher'),
        Node(package='joy_ps5_driver', executable='touchpad', name='touchpad_publisher'),
        Node(package='joy_ps5_driver', executable='combined', name='dual_sense_aggregator'),
    ])
