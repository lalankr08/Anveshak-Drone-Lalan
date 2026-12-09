import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


class SpiralDriver(Node):
    """Drives turtlesim in an outward Archimedean spiral (r = r0 + k*theta)."""

    def __init__(self):
        super().__init__('spiral_driver')
        self.pub = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)

        self.linear_speed = 1.5  # constant linear.x (m/s)
        self.r0 = 0.5            # non-zero initial radius avoids omega -> inf
        self.k = 0.15            # radial expansion per radian
        self.target_theta = 3.0 * 2.0 * math.pi  # at least 3 full loops

        self.dt = 0.04           # 25 Hz (>= 20 Hz)
        self.theta = 0.0
        self.done = False
        self.timer = self.create_timer(self.dt, self.control_loop)

    def control_loop(self):
        if self.done:
            return

        if self.theta >= self.target_theta:
            self.pub.publish(Twist())
            self.get_logger().info('Archimedean spiral (3 loops) complete.')
            self.done = True
            self.timer.cancel()
            return

        r = self.r0 + self.k * self.theta
        omega = self.linear_speed / math.sqrt(r * r + self.k * self.k)

        cmd = Twist()
        cmd.linear.x = self.linear_speed
        cmd.angular.z = omega
        self.pub.publish(cmd)

        self.theta += omega * self.dt


def main(args=None):
    rclpy.init(args=args)
    node = SpiralDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
