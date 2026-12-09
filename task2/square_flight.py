#!/usr/bin/env python3
"""Fly a 10 m x 10 m square at 5 m altitude using MAVROS and ArduPilot."""

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode

ALT = 5.0
SIZE = 10.0
HOLD_SEC = 5.0


class SquareFlight(Node):
    def __init__(self):
        super().__init__("square_flight")
        self.state = State()
        self.pos = None

        self.create_subscription(State, "state", self._on_state, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, "local_position/pose", self._on_pose, qos_profile_sensor_data)
        self.sp_pub = self.create_publisher(PoseStamped, "setpoint_position/local", 10)

        self.mode_cli = self.create_client(SetMode, "set_mode")
        self.arm_cli = self.create_client(CommandBool, "cmd/arming")
        self.takeoff_cli = self.create_client(CommandTOL, "cmd/takeoff")

    def _on_state(self, msg):
        self.state = msg

    def _on_pose(self, msg):
        self.pos = msg.pose.position

    def wait_or_hold(self, cond=None, timeout=30.0, target=None):
        """Spin until `cond()` is True, or hold for `timeout` seconds if `cond` is None."""
        end = time.time() + timeout
        while rclpy.ok() and time.time() < end:
            if target is not None:
                sp = PoseStamped()
                sp.header.stamp = self.get_clock().now().to_msg()
                sp.header.frame_id = "map"
                sp.pose.position.x, sp.pose.position.y, sp.pose.position.z = target
                self.sp_pub.publish(sp)
            if cond is not None and cond():
                return True
            rclpy.spin_once(self, timeout_sec=0.05)
        return cond is None

    def call(self, client, req):
        fut = client.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        return fut.result()

    def run(self):
        if not self.wait_or_hold(lambda: self.state.connected and self.pos is not None, 30.0):
            return self.get_logger().error("Timed out waiting for FCU/pose")

        for cli in (self.mode_cli, self.arm_cli, self.takeoff_cli):
            cli.wait_for_service()

        self.call(self.mode_cli, SetMode.Request(custom_mode="GUIDED"))

        for _ in range(20):
            res = self.call(self.arm_cli, CommandBool.Request(value=True))
            if res and res.success:
                break
            self.wait_or_hold(timeout=2.0)
        else:
            return self.get_logger().error("Arming failed")

        self.call(self.takeoff_cli, CommandTOL.Request(altitude=ALT))
        z0 = self.pos.z
        if not self.wait_or_hold(lambda: self.pos.z >= z0 + ALT - 0.3, 30.0):
            return self.get_logger().error("Takeoff timed out")

        x0, y0, tz = self.pos.x, self.pos.y, z0 + ALT
        corners = [
            (x0 + SIZE, y0, tz),
            (x0 + SIZE, y0 + SIZE, tz),
            (x0, y0 + SIZE, tz),
            (x0, y0, tz),
        ]

        for i, pt in enumerate(corners, 1):
            self.get_logger().info(f"Corner {i}/4: {pt}")
            reached = lambda: math.dist((self.pos.x, self.pos.y, self.pos.z), pt) <= 0.5
            if not self.wait_or_hold(reached, 60.0, target=pt):
                return self.get_logger().error(f"Timed out reaching corner {i}")
            self.get_logger().info(f"Holding {HOLD_SEC} s at corner {i}")
            self.wait_or_hold(timeout=HOLD_SEC, target=pt)

        self.get_logger().info("Landing...")
        self.call(self.mode_cli, SetMode.Request(custom_mode="LAND"))
        self.wait_or_hold(lambda: not self.state.armed, 60.0)
        self.get_logger().info("Landed and disarmed")


def main():
    rclpy.init()
    node = SquareFlight()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
