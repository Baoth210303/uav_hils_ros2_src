#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from __future__ import annotations

import subprocess
import threading
import time
from dataclasses import dataclass
from typing import Optional, Tuple

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from std_msgs.msg import Float32MultiArray


# ============================================================
# Config
# ============================================================
@dataclass
class GazeboMotorBridgeConfig:
    """
    Node 3:
    - ROS2 /motor_cmd -> Gazebo /x500_0/command/motor_speed
    """

    motor_cmd_topic: str = "/motor_cmd"
    gz_motor_topic: str = "/x500_0/command/motor_speed"

    motor_publish_rate_hz: float = 1.0
    motor_command_stale_sec: float = 0.50
    min_change_threshold: float = 20.0
    subprocess_timeout_sec: float = 2.0

    # # Publish rate thấp để tránh nghẽn
    # motor_publish_rate_hz: float = 5.0

    # # Nếu command quá cũ thì coi là stale
    # motor_command_stale_sec: float = 0.20

    # Gửi zero một lần khi stale
    send_zero_on_stale: bool = True

    # # Chỉ publish khi command đổi đủ lớn
    # min_change_threshold: float = 5.0  # rad/s

    # # Timeout cho mỗi lần gọi gz topic
    # subprocess_timeout_sec: float = 0.20

    motor_publish_log_every: int = 20


# ============================================================
# Main node
# ============================================================
class GazeboMotorBridge(Node):
    def __init__(self, cfg: GazeboMotorBridgeConfig) -> None:
        super().__init__("gazebo_motor_bridge")

        self.cfg = cfg

        self._cmd_lock = threading.Lock()
        self._latest_motor_cmd: Optional[Tuple[float, float, float, float]] = None
        self._latest_motor_cmd_time: float = 0.0
        self._last_published_cmd: Optional[Tuple[float, float, float, float]] = None
        self._zero_sent_since_stale: bool = False

        self.motor_pub_count = 0

        self.create_subscription(
            Float32MultiArray,
            self.cfg.motor_cmd_topic,
            self.motor_cmd_cb,
            10,
        )

        self._stop_event = threading.Event()
        self._worker = threading.Thread(
            target=self._motor_publish_worker,
            name="gazebo_motor_publish_worker",
            daemon=True,
        )
        self._worker.start()

        self.get_logger().info("Gazebo motor bridge started")

    def motor_cmd_cb(self, msg: Float32MultiArray) -> None:
        if len(msg.data) < 4:
            self.get_logger().warning("Received /motor_cmd with less than 4 values")
            return

        cmd = (
            float(msg.data[0]),
            float(msg.data[1]),
            float(msg.data[2]),
            float(msg.data[3]),
        )

        with self._cmd_lock:
            self._latest_motor_cmd = cmd
            self._latest_motor_cmd_time = time.monotonic()
            self._zero_sent_since_stale = False

    @staticmethod
    def _cmd_changed_enough(
        old_cmd: Optional[Tuple[float, float, float, float]],
        new_cmd: Tuple[float, float, float, float],
        threshold: float,
    ) -> bool:
        if old_cmd is None:
            return True

        diffs = [abs(a - b) for a, b in zip(old_cmd, new_cmd)]
        return any(d > threshold for d in diffs)

    def _publish_motor_speed_to_gazebo(
        self,
        w0: float,
        w1: float,
        w2: float,
        w3: float,
    ) -> None:
        payload = f"velocity: [{w0}, {w1}, {w2}, {w3}]"

        cmd = [
            "gz",
            "topic",
            "-t",
            self.cfg.gz_motor_topic,
            "-m",
            "gz.msgs.Actuators",
            "-p",
            payload,
        ]

        try:
            subprocess.run(
                cmd,
                check=False,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                timeout=self.cfg.subprocess_timeout_sec,
            )

            self.motor_pub_count += 1
            self._last_published_cmd = (w0, w1, w2, w3)

            if self.motor_pub_count % self.cfg.motor_publish_log_every == 0:
                self.get_logger().info(
                    f"Published motor speeds to Gazebo: "
                    f"[{w0:.1f}, {w1:.1f}, {w2:.1f}, {w3:.1f}]"
                )

        except subprocess.TimeoutExpired:
            self.get_logger().warning("Gazebo motor publish timeout")
        except Exception as e:
            self.get_logger().error(f"Failed to publish motor speed to Gazebo: {e}")

    def _motor_publish_worker(self) -> None:
        period = 1.0 / self.cfg.motor_publish_rate_hz

        while not self._stop_event.is_set():
            with self._cmd_lock:
                cmd = self._latest_motor_cmd
                cmd_time = self._latest_motor_cmd_time
                zero_sent = self._zero_sent_since_stale

            now = time.monotonic()

            if cmd is not None and (now - cmd_time) <= self.cfg.motor_command_stale_sec:
                if self._cmd_changed_enough(
                    self._last_published_cmd,
                    cmd,
                    self.cfg.min_change_threshold,
                ):
                    self._publish_motor_speed_to_gazebo(*cmd)
            else:
                if self.cfg.send_zero_on_stale and not zero_sent:
                    self._publish_motor_speed_to_gazebo(0.0, 0.0, 0.0, 0.0)
                    with self._cmd_lock:
                        self._zero_sent_since_stale = True

            self._stop_event.wait(period)

    def shutdown_worker(self) -> None:
        self._stop_event.set()
        if self._worker.is_alive():
            self._worker.join(timeout=1.0)

    def destroy_node(self) -> bool:
        self.shutdown_worker()
        return super().destroy_node()


# ============================================================
# Main
# ============================================================
def main() -> None:
    rclpy.init()

    cfg = GazeboMotorBridgeConfig(
        motor_cmd_topic="/motor_cmd",
        gz_motor_topic="/x500_0/command/motor_speed",
        motor_publish_rate_hz=5.0,
        motor_command_stale_sec=0.20,
        send_zero_on_stale=True,
        min_change_threshold=5.0,
        subprocess_timeout_sec=0.20,
        motor_publish_log_every=20,
    )

    node = GazeboMotorBridge(cfg)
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