"""A small node that logs a counter, to check that the package runs."""

import rclpy
from rclpy.node import Node


class Tester(Node):
    """Log a counter once per second."""

    def __init__(self):
        super().__init__('tester')
        self.get_logger().info('Tester node started')
        self.create_timer(1, self.timer_callback)
        self.counter = 0

    def timer_callback(self):
        """Log the next counter value."""
        self.counter += 1
        self.get_logger().info(f'Counter: {self.counter}')


def main(args=None):
    rclpy.init(args=args)
    tester = Tester()
    try:
        rclpy.spin(tester)
    except KeyboardInterrupt:
        pass
    finally:
        tester.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
