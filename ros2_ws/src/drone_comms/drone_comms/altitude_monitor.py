import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32

ALTITUDE_THRESHOLD = 5.0


class AltitudeMonitor(Node):
    """Subscribes to /altitude and logs a warning above ALTITUDE_THRESHOLD."""

    def __init__(self):
        super().__init__('altitude_monitor')
        self.subscription = self.create_subscription(
            Float32,
            '/altitude',
            self.listener_callback,
            10,
        )

    def listener_callback(self, msg):
        if msg.data > ALTITUDE_THRESHOLD:
            self.get_logger().warn(
                f'ALTITUDE WARNING: {msg.data:.2f} m exceeds {ALTITUDE_THRESHOLD:.2f} m!'
            )
        else:
            self.get_logger().info(f'Altitude safe: {msg.data:.2f} m')


def main(args=None):
    rclpy.init(args=args)
    node = AltitudeMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
