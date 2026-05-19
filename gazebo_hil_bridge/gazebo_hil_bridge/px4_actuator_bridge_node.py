#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from __future__ import annotations

import time
from dataclasses import dataclass

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from std_msgs.msg import Float32MultiArray

from pymavlink import mavutil

import math


# ============================================================
# Config
# ============================================================
@dataclass
class Px4ActuatorBridgeConfig:
    """
    Node 2:
    - PX4 MAVLink actuator stream -> ROS2 /motor_cmd
    """

    mavlink_actuator_input: str = "udpin:127.0.0.1:14570"
    motor_cmd_topic: str = "/motor_cmd"

    actuator_poll_rate_hz: float = 200.0
    max_rot_velocity: float = 1000.0

    actuator_log_every: int = 20


# ============================================================
# Main node
# ============================================================
class Px4ActuatorBridge(Node):
    def __init__(self, cfg: Px4ActuatorBridgeConfig) -> None:
        super().__init__("px4_actuator_bridge")

        self.cfg = cfg

        self.motor_cmd_pub = self.create_publisher(
            Float32MultiArray,
            self.cfg.motor_cmd_topic,
            10,
        )

        self.mav_in = self._connect_mavlink_input()
        self.actuator_recv_count = 0

        self.timer = self.create_timer(
            1.0 / self.cfg.actuator_poll_rate_hz,
            self.recv_and_publish_motor_cmd,
        )

        self.get_logger().info("PX4 actuator bridge started")

    def _connect_mavlink_input(self):
        endpoint = self.cfg.mavlink_actuator_input

        mav_in = mavutil.mavlink_connection(
            endpoint,
            source_system=202,
            source_component=201,
        )

        self.get_logger().info(
            f"Listening actuator MAVLink on {endpoint}"
        )
        return mav_in

    @staticmethod
    def clamp(value: float, low: float, high: float) -> float:
        return max(low, min(high, value))

    def recv_and_publish_motor_cmd(self) -> None:
        try:
            msg = self.mav_in.recv_match(type="HIL_ACTUATOR_CONTROLS", blocking=False)
        except Exception as e:
            self.get_logger().error(f"Error receiving actuator MAVLink: {e}")
            return

        if msg is None:
            return

        self.actuator_recv_count += 1

        u0 = float(msg.controls[0])
        u1 = float(msg.controls[1])
        u2 = float(msg.controls[2])
        u3 = float(msg.controls[3])

        if self.actuator_recv_count % self.cfg.actuator_log_every == 0:
            self.get_logger().info(
                f"HIL_ACTUATOR_CONTROLS: [{u0:.3f}, {u1:.3f}, {u2:.3f}, {u3:.3f}]"
            )

        # Với setup hiện tại, PX4 đang ra gần 0..1
        u0 = self.clamp(u0, 0.0, 1.0)
        u1 = self.clamp(u1, 0.0, 1.0)
        u2 = self.clamp(u2, 0.0, 1.0)
        u3 = self.clamp(u3, 0.0, 1.0)

        w0 = math.sqrt(u0) * self.cfg.max_rot_velocity
        w1 = math.sqrt(u1) * self.cfg.max_rot_velocity
        w2 = math.sqrt(u2) * self.cfg.max_rot_velocity
        w3 = math.sqrt(u3) * self.cfg.max_rot_velocity

        ros_msg = Float32MultiArray()
        ros_msg.data = [w0, w1, w2, w3]
        self.motor_cmd_pub.publish(ros_msg)


# ============================================================
# Main
# ============================================================
def main() -> None:
    rclpy.init()

    cfg = Px4ActuatorBridgeConfig(
        mavlink_actuator_input="udpin:127.0.0.1:14570",
        motor_cmd_topic="/motor_cmd",
        actuator_poll_rate_hz=200.0,
        max_rot_velocity=1000.0,
        actuator_log_every=20,
    )

    node = Px4ActuatorBridge(cfg)
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()