import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


class DiamondDriver(Node):
    """Drives turtlesim in a closed diamond shape using a ROS2 timer."""

    def __init__(self):
        super().__init__('diamond_driver')
        self.pub = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)

        self.linear_speed = 1.5   # m/s
        self.angular_speed = 1.5  # rad/s
        self.side_length = 2.0    # m

        t_drive = self.side_length / self.linear_speed
        t_turn_90 = (math.pi / 2.0) / self.angular_speed
        t_turn_45 = (math.pi / 4.0) / self.angular_speed
        t_stop = 0.1

        # Sequence: tilt 45 deg, 4x (drive + 90 deg turn), untilt -45 deg
        self.phases = [('turn', t_turn_45, self.angular_speed), ('stop', t_stop, 0.0)]
        for _ in range(4):
            self.phases.append(('drive', t_drive, self.linear_speed))
            self.phases.append(('stop', t_stop, 0.0))
            self.phases.append(('turn', t_turn_90, self.angular_speed))
            self.phases.append(('stop', t_stop, 0.0))
        self.phases.append(('turn', t_turn_45, -self.angular_speed))
        self.phases.append(('stop', t_stop, 0.0))

        self.phase_idx = 0
        self.phase_start = self.get_clock().now()
        self.done = False
        self.timer = self.create_timer(0.02, self.control_loop)  # 50 Hz

    def control_loop(self):
        if self.done:
            return

        now = self.get_clock().now()
        elapsed = (now - self.phase_start).nanoseconds / 1e9
        kind, duration, speed = self.phases[self.phase_idx]

        if elapsed >= duration:
            self.phase_idx += 1
            if self.phase_idx >= len(self.phases):
                self.pub.publish(Twist())
                self.get_logger().info('Closed diamond complete.')
                self.done = True
                self.timer.cancel()
                return
            self.phase_start = now
            kind, duration, speed = self.phases[self.phase_idx]

        cmd = Twist()
        if kind == 'drive':
            cmd.linear.x = speed
        elif kind == 'turn':
            cmd.angular.z = speed
        self.pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = DiamondDriver()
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
