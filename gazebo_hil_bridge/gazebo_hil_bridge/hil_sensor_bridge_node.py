#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass
from typing import Optional, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from sensor_msgs.msg import Imu
from sensor_msgs.msg import MagneticField
from sensor_msgs.msg import FluidPressure
from sensor_msgs.msg import NavSatFix
from nav_msgs.msg import Odometry

from pymavlink import mavutil


# ============================================================
# Config
# ============================================================
@dataclass
class BridgeConfig:
    """
    Node 1:
    - Gazebo / ROS 2 -> MAVLink HIL_SENSOR, HIL_GPS -> Pixhawk

    Bản này bổ sung:
    - subscribe Odometry để lấy vận tốc thật cho HIL_GPS
    """

    # MAVLink output sang router (router sẽ đẩy tiếp vào Pixhawk)
    mavlink_endpoint: str = "udpout:127.0.0.1:14560"

    # Baudrate chỉ dùng nếu endpoint là serial /dev/ttyACM*
    baudrate: int = 921600

    # Topic Odometry để lấy velocity thật
    # Nếu topic của bạn khác /odom thì sửa tại đây
    odom_topic: str = "/odom"

    # Tần số gửi HIL
    hil_sensor_rate_hz: float = 250.0
    hil_gps_rate_hz: float = 10.0

    # Áp suất mực nước biển chuẩn để tính pressure altitude
    sea_level_hpa: float = 1013.25

    # Nhiệt độ mặc định nếu chưa có cảm biến nhiệt
    default_temperature_degC: float = 20.0

    # Log mỗi bao nhiêu lần
    sensor_log_every: int = 500
    gps_log_every: int = 20


# ============================================================
# Cache dữ liệu sensor gần nhất
# ============================================================
@dataclass
class SensorCache:
    imu: Optional[Imu] = None
    mag: Optional[MagneticField] = None
    baro: Optional[FluidPressure] = None
    gps: Optional[NavSatFix] = None
    odom: Optional[Odometry] = None


# ============================================================
# Main node
# ============================================================
class HilSensorBridge(Node):
    def __init__(self, cfg: BridgeConfig) -> None:
        super().__init__("hil_sensor_bridge")

        self.cfg = cfg
        self.cache = SensorCache()

        # Lock cho cache sensor
        self._cache_lock = threading.Lock()

        # Lock cho MAVLink send
        self._mav_send_lock = threading.Lock()

        # Cờ dừng worker
        self._stop_event = threading.Event()

        # QoS:
        # Dùng BEST_EFFORT + depth=1 để luôn lấy mẫu mới nhất,
        # tránh backlog làm sender thread bị "đuổi theo quá khứ".
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # ----------------------------------------------------
        # ROS2 sensor inputs
        # ----------------------------------------------------
        self.create_subscription(Imu, "/imu", self.imu_cb, sensor_qos)
        self.create_subscription(MagneticField, "/mag", self.mag_cb, sensor_qos)
        self.create_subscription(FluidPressure, "/baro", self.baro_cb, sensor_qos)
        self.create_subscription(NavSatFix, "/gps", self.gps_cb, sensor_qos)

        # Odometry để lấy velocity thật cho HIL_GPS
        self.create_subscription(Odometry, self.cfg.odom_topic, self.odom_cb, sensor_qos)

        # ----------------------------------------------------
        # MAVLink output
        # ----------------------------------------------------
        self.mav = self._connect_mavlink_output()

        # ----------------------------------------------------
        # Counters
        # ----------------------------------------------------
        self.sensor_send_count = 0
        self.gps_send_count = 0

        # ----------------------------------------------------
        # Worker threads
        # ----------------------------------------------------
        self._sensor_thread = threading.Thread(
            target=self._sensor_sender_worker,
            name="hil_sensor_sender",
            daemon=True,
        )
        self._gps_thread = threading.Thread(
            target=self._gps_sender_worker,
            name="hil_gps_sender",
            daemon=True,
        )

        self._sensor_thread.start()
        self._gps_thread.start()

        self.get_logger().info(
            f"HIL sensor bridge started | odom topic: {self.cfg.odom_topic}"
        )

    # ========================================================
    # MAVLink connection
    # ========================================================
    def _connect_mavlink_output(self):
        endpoint = self.cfg.mavlink_endpoint

        if endpoint.startswith("/dev/"):
            mav = mavutil.mavlink_connection(
                endpoint,
                baud=self.cfg.baudrate,
                source_system=201,
                source_component=200,
            )
            self.get_logger().info("Waiting for MAVLink heartbeat from Pixhawk...")
            mav.wait_heartbeat(timeout=30)
            self.get_logger().info(
                f"Heartbeat OK: sys={mav.target_system}, comp={mav.target_component}"
            )
            return mav

        mav = mavutil.mavlink_connection(
            endpoint,
            source_system=201,
            source_component=200,
        )
        self.get_logger().info(
            f"Using UDP MAVLink endpoint: {endpoint} (no heartbeat wait)"
        )
        return mav

    # ========================================================
    # ROS callbacks
    # ========================================================
    def imu_cb(self, msg: Imu) -> None:
        with self._cache_lock:
            self.cache.imu = msg

    def mag_cb(self, msg: MagneticField) -> None:
        with self._cache_lock:
            self.cache.mag = msg

    def baro_cb(self, msg: FluidPressure) -> None:
        with self._cache_lock:
            self.cache.baro = msg

    def gps_cb(self, msg: NavSatFix) -> None:
        with self._cache_lock:
            self.cache.gps = msg

    def odom_cb(self, msg: Odometry) -> None:
        with self._cache_lock:
            self.cache.odom = msg

    # ========================================================
    # Helpers
    # ========================================================
    @staticmethod
    def pa_to_hpa(pressure_pa: float) -> float:
        return pressure_pa / 100.0

    def pressure_altitude_from_hpa(self, pressure_hpa: float) -> float:
        p0 = self.cfg.sea_level_hpa
        if pressure_hpa <= 0.0:
            return 0.0
        return 44330.0 * (1.0 - (pressure_hpa / p0) ** 0.190295)

    @staticmethod
    def now_usec() -> int:
        return int(time.time() * 1e6)

    def _sleep_until(self, next_time: float) -> float:
        """
        Sleep tới mốc next_time theo time.monotonic().
        Nếu đã trễ quá nhiều thì trả lại now để caller tự resync.
        """
        now = time.monotonic()
        remaining = next_time - now
        if remaining > 0:
            self._stop_event.wait(remaining)
            return next_time
        return now

    @staticmethod
    def _quat_rotate_body_to_world(
        vx_b: float,
        vy_b: float,
        vz_b: float,
        qx: float,
        qy: float,
        qz: float,
        qw: float,
    ) -> Tuple[float, float, float]:
        """
        Rotate vector từ body frame -> world frame bằng quaternion pose.
        ROS Odometry pose orientation được hiểu là orientation của body trong world.

        Trả về world-frame velocity theo ENU.
        """
        # Rotation matrix từ quaternion
        r11 = 1.0 - 2.0 * (qy * qy + qz * qz)
        r12 = 2.0 * (qx * qy - qz * qw)
        r13 = 2.0 * (qx * qz + qy * qw)

        r21 = 2.0 * (qx * qy + qz * qw)
        r22 = 1.0 - 2.0 * (qx * qx + qz * qz)
        r23 = 2.0 * (qy * qz - qx * qw)

        r31 = 2.0 * (qx * qz - qy * qw)
        r32 = 2.0 * (qy * qz + qx * qw)
        r33 = 1.0 - 2.0 * (qx * qx + qy * qy)

        vx_w = r11 * vx_b + r12 * vy_b + r13 * vz_b
        vy_w = r21 * vx_b + r22 * vy_b + r23 * vz_b
        vz_w = r31 * vx_b + r32 * vy_b + r33 * vz_b

        return vx_w, vy_w, vz_w

    def _extract_gps_velocity_from_odom(
        self,
        odom: Optional[Odometry],
    ) -> Tuple[int, int, int, int, int]:
        """
        Lấy velocity thật từ Odometry rồi đổi sang trường của MAVLink HIL_GPS:

        - vn_cms: North velocity (cm/s)
        - ve_cms: East velocity (cm/s)
        - vd_cms: Down velocity (cm/s)
        - vel_cms: ground speed 2D (cm/s)
        - cog_cdeg: course over ground (centi-deg)

        Giả định:
        - ROS world frame là ENU
        - Odometry.twist.twist.linear là body-frame velocity
        - Pose quaternion cho phép quay body -> world
        """
        if odom is None:
            return 0, 0, 0, 0, 0

        # Body-frame linear velocity
        vx_b = float(odom.twist.twist.linear.x)
        vy_b = float(odom.twist.twist.linear.y)
        vz_b = float(odom.twist.twist.linear.z)

        # Body orientation in world
        qx = float(odom.pose.pose.orientation.x)
        qy = float(odom.pose.pose.orientation.y)
        qz = float(odom.pose.pose.orientation.z)
        qw = float(odom.pose.pose.orientation.w)

        # Rotate body velocity -> world ENU velocity
        vx_e, vy_n, vz_u = self._quat_rotate_body_to_world(
            vx_b, vy_b, vz_b, qx, qy, qz, qw
        )

        # ENU -> NED
        v_n = vy_n
        v_e = vx_e
        v_d = -vz_u

        vn_cms = int(round(v_n * 100.0))
        ve_cms = int(round(v_e * 100.0))
        vd_cms = int(round(v_d * 100.0))

        # Ground speed 2D
        vel_cms = int(round(math.hypot(v_n, v_e) * 100.0))

        # Course over ground
        if vel_cms > 0:
            cog_deg = math.degrees(math.atan2(v_e, v_n))
            if cog_deg < 0.0:
                cog_deg += 360.0
            cog_cdeg = int(round(cog_deg * 100.0))
        else:
            cog_cdeg = 0

        return vn_cms, ve_cms, vd_cms, vel_cms, cog_cdeg

    # ========================================================
    # Worker: send HIL_SENSOR
    # ========================================================
    def _sensor_sender_worker(self) -> None:
        period = 1.0 / self.cfg.hil_sensor_rate_hz
        next_time = time.monotonic() + period

        while not self._stop_event.is_set():
            with self._cache_lock:
                imu = self.cache.imu
                mag = self.cache.mag
                baro = self.cache.baro

            if imu is not None and mag is not None and baro is not None:
                try:
                    self._send_hil_sensor_once(imu, mag, baro)
                except Exception as e:
                    self.get_logger().error(f"HIL_SENSOR send failed: {e}")

            self._sleep_until(next_time)
            now = time.monotonic()

            # Nếu bị trễ quá 2 chu kỳ thì resync để tránh trôi vô hạn
            if now - next_time > 2.0 * period:
                next_time = now + period
            else:
                next_time += period

    def _send_hil_sensor_once(
        self,
        imu: Imu,
        mag: MagneticField,
        baro: FluidPressure,
    ) -> None:
        # ROS/Gazebo base_link: FLU
        # PX4 body frame: FRD
        xacc = float(imu.linear_acceleration.x)
        yacc = -float(imu.linear_acceleration.y)
        zacc = -float(imu.linear_acceleration.z)

        xgyro = float(imu.angular_velocity.x)
        ygyro = -float(imu.angular_velocity.y)
        zgyro = -float(imu.angular_velocity.z)

        # Mapping đã test để PX4 READY
        xmag = float(mag.magnetic_field.x)
        ymag = float(mag.magnetic_field.y)
        zmag = -float(mag.magnetic_field.z)

        abs_pressure_hpa = self.pa_to_hpa(float(baro.fluid_pressure))
        diff_pressure_hpa = 0.0
        pressure_alt_m = self.pressure_altitude_from_hpa(abs_pressure_hpa)
        temperature_degC = self.cfg.default_temperature_degC

        flags = 0
        flags |= 1       # xacc
        flags |= 2       # yacc
        flags |= 4       # zacc
        flags |= 8       # xgyro
        flags |= 16      # ygyro
        flags |= 32      # zgyro
        flags |= 64      # xmag
        flags |= 128     # ymag
        flags |= 256     # zmag
        flags |= 512     # abs_pressure
        flags |= 1024    # diff_pressure
        flags |= 2048    # pressure_alt
        flags |= 4096    # temperature

        with self._mav_send_lock:
            self.mav.mav.hil_sensor_send(
                self.now_usec(),
                xacc,
                yacc,
                zacc,
                xgyro,
                ygyro,
                zgyro,
                xmag,
                ymag,
                zmag,
                abs_pressure_hpa,
                diff_pressure_hpa,
                pressure_alt_m,
                temperature_degC,
                flags,
                0,
            )

        self.sensor_send_count += 1
        if self.sensor_send_count % self.cfg.sensor_log_every == 0:
            self.get_logger().info("HIL_SENSOR is being sent")

    # ========================================================
    # Worker: send HIL_GPS
    # ========================================================
    def _gps_sender_worker(self) -> None:
        period = 1.0 / self.cfg.hil_gps_rate_hz
        next_time = time.monotonic() + period

        while not self._stop_event.is_set():
            with self._cache_lock:
                gps = self.cache.gps
                odom = self.cache.odom

            if gps is not None:
                try:
                    self._send_hil_gps_once(gps, odom)
                except Exception as e:
                    self.get_logger().error(f"HIL_GPS send failed: {e}")

            self._sleep_until(next_time)
            now = time.monotonic()

            if now - next_time > 2.0 * period:
                next_time = now + period
            else:
                next_time += period

    def _send_hil_gps_once(
        self,
        gps: NavSatFix,
        odom: Optional[Odometry],
    ) -> None:
        if math.isnan(gps.latitude) or math.isnan(gps.longitude) or math.isnan(gps.altitude):
            return

        lat_deg_e7 = int(gps.latitude * 1e7)
        lon_deg_e7 = int(gps.longitude * 1e7)
        alt_mm = int(gps.altitude * 1000.0)

        # Lấy velocity thật từ odometry
        vn_cms, ve_cms, vd_cms, vel_cms, cog_cdeg = self._extract_gps_velocity_from_odom(
            odom
        )

        fix_type = 3
        eph = 100
        epv = 100
        satellites_visible = 10

        with self._mav_send_lock:
            self.mav.mav.hil_gps_send(
                self.now_usec(),
                fix_type,
                lat_deg_e7,
                lon_deg_e7,
                alt_mm,
                eph,
                epv,
                vel_cms,
                vn_cms,
                ve_cms,
                vd_cms,
                cog_cdeg,
                satellites_visible,
            )

        self.gps_send_count += 1
        if self.gps_send_count % self.cfg.gps_log_every == 0:
            self.get_logger().info(
                f"HIL_GPS is being sent | vn={vn_cms} ve={ve_cms} vd={vd_cms} vel={vel_cms} cog={cog_cdeg}"
            )

    # ========================================================
    # Clean shutdown
    # ========================================================
    def shutdown_workers(self) -> None:
        self._stop_event.set()

        if self._sensor_thread.is_alive():
            self._sensor_thread.join(timeout=1.0)

        if self._gps_thread.is_alive():
            self._gps_thread.join(timeout=1.0)

    def destroy_node(self) -> bool:
        self.shutdown_workers()
        return super().destroy_node()


# ============================================================
# Main
# ============================================================
def main() -> None:
    rclpy.init()

    cfg = BridgeConfig(
        mavlink_endpoint="udpout:127.0.0.1:14560",
        baudrate=921600,
        odom_topic="/odom",   # sửa nếu odom của bạn nằm ở topic khác
        hil_sensor_rate_hz=250.0,
        hil_gps_rate_hz=10.0,
        sensor_log_every=500,
        gps_log_every=20,
    )

    node = HilSensorBridge(cfg)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()