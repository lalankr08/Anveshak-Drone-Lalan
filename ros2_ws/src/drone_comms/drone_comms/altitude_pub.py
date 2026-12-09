import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32


class AltitudePublisher(Node):
    """Publishes simulated climbing drone altitude on /altitude at 1 Hz."""

    def __init__(self):
        super().__init__('altitude_publisher')
        self.publisher_ = self.create_publisher(Float32, '/altitude', 10)
        self.altitude = 0.0
        self.timer = self.create_timer(1.0, self.timer_callback)

    def timer_callback(self):
        msg = Float32()
        msg.data = self.altitude
        self.publisher_.publish(msg)
        self.get_logger().info(f'Publishing altitude: {msg.data:.2f} m')
        self.altitude += 1.0


def main(args=None):
    rclpy.init(args=args)
    node = AltitudePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
