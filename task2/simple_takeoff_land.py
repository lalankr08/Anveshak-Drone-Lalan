#!/usr/bin/env python3
"""GUIDED -> arm -> takeoff 5 m -> hold 5 s -> land, via MAVROS (ArduPilot)."""

import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode

TARGET_ALT = 5.0      # metres
ALT_TOLERANCE = 0.3   # consider "reached" within this many metres
HOLD_TIME = 5.0       # seconds


class SimpleFlight(Node):
    def __init__(self):
        super().__init__("simple_flight")
        self.state = State()
        self.alt = 0.0

        self.create_subscription(
            State, "state", self._state_cb, qos_profile_sensor_data
        )
        self.create_subscription(
            PoseStamped, "local_position/pose", self._pose_cb, qos_profile_sensor_data
        )

        self.mode_cli = self.create_client(SetMode, "set_mode")
        self.arm_cli = self.create_client(CommandBool, "cmd/arming")
        self.takeoff_cli = self.create_client(CommandTOL, "cmd/takeoff")

    def _state_cb(self, msg):
        self.state = msg

    def _pose_cb(self, msg):
        self.alt = msg.pose.position.z

    # ---------- helpers ----------
    def spin_for(self, seconds):
        end = time.time() + seconds
        while rclpy.ok() and time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_until(self, cond, timeout, what):
        end = time.time() + timeout
        while rclpy.ok() and time.time() < end:
            if cond():
                return True
            rclpy.spin_once(self, timeout_sec=0.05)
        self.get_logger().error(f"Timed out waiting for: {what}")
        return False

    def call(self, client, request):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        return future.result()

    # ---------- steps ----------
    def set_mode(self, mode):
        res = self.call(self.mode_cli, SetMode.Request(custom_mode=mode))
        ok = res is not None and res.mode_sent
        self.get_logger().info(f"Set mode {mode}: {'ok' if ok else 'FAILED'}")
        return ok

    def arm(self, retries=20):
        # Arming is rejected until the EKF has a GPS lock, so retry for a while.
        for _ in range(retries):
            res = self.call(self.arm_cli, CommandBool.Request(value=True))
            if res is not None and res.success:
                self.get_logger().info("Armed")
                return True
            self.get_logger().info("Arming rejected (EKF not ready?), retrying...")
            self.spin_for(2.0)
        return False

    def takeoff(self, alt):
        res = self.call(self.takeoff_cli, CommandTOL.Request(altitude=alt))
        ok = res is not None and res.success
        self.get_logger().info(f"Takeoff command: {'ok' if ok else 'FAILED'}")
        return ok

    def run(self):
        if not self.wait_until(lambda: self.state.connected, 30.0, "FCU connection"):
            return
        for cli in (self.mode_cli, self.arm_cli, self.takeoff_cli):
            cli.wait_for_service()

        if not self.set_mode("GUIDED"):
            return
        if not self.arm():
            return
        if not self.takeoff(TARGET_ALT):
            return

        reached = self.wait_until(
            lambda: self.alt >= TARGET_ALT - ALT_TOLERANCE,
            30.0,
            f"altitude {TARGET_ALT} m",
        )
        if not reached:
            return
        self.get_logger().info(f"Reached {self.alt:.2f} m, holding {HOLD_TIME} s")
        self.spin_for(HOLD_TIME)

        self.get_logger().info("Landing")
        self.set_mode("LAND")
        self.wait_until(lambda: not self.state.armed, 60.0, "disarm after landing")
        self.get_logger().info("Landed and disarmed")


def main():
    rclpy.init()
    node = SimpleFlight()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
