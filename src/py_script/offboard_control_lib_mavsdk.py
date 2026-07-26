#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
OffboardControl + Vehicle 封装（MAVSDK 版本，替代 ROS2）
兼容 grid_scan.py，无需修改上层代码。
"""

import asyncio
import threading
import time
import math
import logging
from mavsdk import System
from mavsdk.offboard import PositionNedYaw, VelocityNedYaw, OffboardError
from mavsdk.telemetry import LandedState

# ---------------- 常量定义 | Constants ----------------
DISTANCE_TOLERANCE = 0.5
YAW_TOLERANCE = 0.1
namespace = ''

MAX_HORIZONTAL_SPEED = 5.0
MAX_VERTICAL_SPEED = 3.0
MAX_YAW_RATE = 1.0

# ---------------- 日志初始化 | Logging ----------------
logging.basicConfig(
    level=logging.INFO,
    format='%(asctime)s [%(levelname)s] %(message)s'
)


class _LoggerProxy:
    """兼容 ROS2 rclpy 日志接口的代理类"""
    def info(self, msg):
        logging.info(msg)

    def warning(self, msg):
        logging.warning(msg)

    def error(self, msg):
        logging.error(msg)


class _PosENU:
    """ENU 位置数据结构，兼容 ROS2 px4_msgs 字段"""
    def __init__(self):
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0
        self.heading = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.vz = 0.0


class _VehicleStatus:
    """飞行器状态结构，兼容 ROS2 px4_msgs 字段"""
    def __init__(self):
        self.nav_state = 0
        self.arming_state = 0
        self.landed_state = 0


# ---------------- OffboardControl ----------------
class OffboardControl:
    """
    MAVSDK 底层飞控命令接口：替代 ROS2 Node，提供 Offboard 控制、遥测订阅、参数修改
    """

    def __init__(self, system_address=None):
        import os
        if system_address is None:
            system_address = os.environ.get("OFFBOARD_CONNECTION", "serial:///dev/ttyACM0:921600")
        self._logger = _LoggerProxy()
        self._logger.info(f"🚀 [INIT] Initializing MAVSDK OffboardControl (connect={system_address})...")

        # 状态变量
        self.vehicle_local_position_enu = _PosENU()
        self.vehicle_local_position_ned = _PosENU()  # 复用结构存 NED 速度
        self.vehicle_status = _VehicleStatus()
        self.vehicle_attitude = None
        self.lidar_scan = None
        self.home_position = [0.0, 0.0, 0.0]
        self.lock = threading.Lock()
        self.target = (0.0, 0.0, 0.0, 0.0)  # (x, y, z, yaw) ENU
        self.control_mode = 'position'
        self.offboard_setpoint_counter = 0
        self.vehicle_local_position_received = False
        self.is_takeoff_complete = False
        self.target_reached = False
        self.dwa_active = False
        self.yaw_rate_frd = 0.0

        # 心跳控制
        self.stop_heartbeat = threading.Event()
        self.heartbeat_hz = 20
        self.heartbeat_thread = None

        # MAVSDK asyncio 后端：独立线程运行事件循环
        self._loop = asyncio.new_event_loop()
        self._thread = threading.Thread(target=self._run_loop, daemon=True)
        self._thread.start()
        self.drone = System()

        # 连接飞控
        self._run_async(self._connect(system_address), timeout=30.0)
        self._logger.info("✅ [INIT] MAVSDK connected!")

        # 启动遥测订阅
        self._start_telemetry()

        # 启动心跳线程（预热 Offboard setpoint）
        self.heartbeat_thread_start()

        self._logger.info("✅ [INIT] OffboardControl initialized successfully!")

    # ---------- asyncio 基础设施 ----------
    def _run_loop(self):
        asyncio.set_event_loop(self._loop)
        self._loop.run_forever()

    def _run_async(self, coro, timeout=30.0):
        """在主事件循环线程中安全执行协程并阻塞等待结果"""
        future = asyncio.run_coroutine_threadsafe(coro, self._loop)
        return future.result(timeout=timeout)

    async def _connect(self, system_address):
        await self.drone.connect(system_address=system_address)
        async for state in self.drone.core.connection_state():
            if state.is_connected:
                return True
        raise TimeoutError("MAVSDK connection timeout")

    # ---------- 遥测订阅 ----------
    def _start_telemetry(self):
        async def pos_vel_loop():
            async for pv in self.drone.telemetry.position_velocity_ned():
                p = pv.position
                v = pv.velocity
                with self.lock:
                    # NED -> ENU
                    self.vehicle_local_position_enu.x = p.east_m
                    self.vehicle_local_position_enu.y = p.north_m
                    self.vehicle_local_position_enu.z = -p.down_m
                    self.vehicle_local_position_enu.vx = v.east_m_s
                    self.vehicle_local_position_enu.vy = v.north_m_s
                    self.vehicle_local_position_enu.vz = -v.down_m_s
                    self.vehicle_local_position_received = True

        async def heading_loop():
            async for h in self.drone.telemetry.heading():
                with self.lock:
                    # MAVSDK heading: 0=North, CW positive (degrees)
                    # ENU heading: 0=East, CCW positive (radians)
                    self.vehicle_local_position_enu.heading = math.radians(90.0 - h.heading_deg)

        async def landed_state_loop():
            async for ls in self.drone.telemetry.landed_state():
                with self.lock:
                    self.vehicle_status.landed_state = ls
                    if ls == LandedState.ON_GROUND:
                        self.vehicle_status.arming_state = 0
                    else:
                        self.vehicle_status.arming_state = 1

        asyncio.run_coroutine_threadsafe(pos_vel_loop(), self._loop)
        asyncio.run_coroutine_threadsafe(heading_loop(), self._loop)
        asyncio.run_coroutine_threadsafe(landed_state_loop(), self._loop)

    # ---------- 心跳机制 ----------
    def heartbeat_thread_start(self):
        self.stop_heartbeat.clear()
        self.heartbeat_thread = threading.Thread(target=self._heartbeat_loop, daemon=True)
        self.heartbeat_thread.start()
        self._logger.info(f"🔁 [HEARTBEAT] Started at {self.heartbeat_hz} Hz")

    def _heartbeat_loop(self):
        rate = 1.0 / float(self.heartbeat_hz)
        while not self.stop_heartbeat.is_set():
            try:
                self._publish_current_setpoint()
                self.offboard_setpoint_counter += 1
            except Exception as e:
                self._logger.error(f"[HEARTBEAT] Exception: {e}")
            time.sleep(rate)
        self._logger.info("⏹️ [HEARTBEAT] Heartbeat thread exiting")

    def _publish_current_setpoint(self):
        mode = self.control_mode
        target = self.target
        if mode == 'position':
            x, y, z, yaw = target
            north_m, east_m, down_m = self.enu_to_ned(x, y, z)
            # ENU yaw (rad, 0=East, CCW) → NED yaw (deg, 0=North, CW)
            yaw_ned_deg = math.degrees(-yaw + math.radians(90))
            # 归一化到 [-180, 180]
            while yaw_ned_deg > 180.0:
                yaw_ned_deg -= 360.0
            while yaw_ned_deg < -180.0:
                yaw_ned_deg += 360.0
            asyncio.run_coroutine_threadsafe(
                self.drone.offboard.set_position_ned(
                    PositionNedYaw(north_m, east_m, down_m, yaw_ned_deg)
                ),
                self._loop
            )
        elif mode == 'velocity':
            vx, vy, vz, yawspeed = target
            north_m_s, east_m_s, down_m_s = self.enu_to_ned(vx, vy, vz)
            # yawspeed: ENU (rad/s, CCW positive) → NED (deg/s, CW positive)
            yawspeed_ned_deg = math.degrees(-yawspeed)
            asyncio.run_coroutine_threadsafe(
                self.drone.offboard.set_velocity_ned(
                    VelocityNedYaw(north_m_s, east_m_s, down_m_s, yawspeed_ned_deg)
                ),
                self._loop
            )

    def publish_current_setpoint(self):
        self._publish_current_setpoint()

    def set_control_mode(self, mode: str):
        if mode in ['position', 'velocity', 'attitude']:
            self.control_mode = mode
            self._logger.info(f"🔄 [MODE] Switched to {mode} control mode")
        else:
            self._logger.error(f"❌ [MODE] Invalid control mode: {mode}")

    def update_position_setpoint(self, x: float, y: float, z: float, yaw: float):
        if self.control_mode != 'position':
            self.set_control_mode('position')
        self.target = (float(x), float(y), float(z), float(yaw))

    def update_velocity_setpoint(self, vx: float, vy: float, vz: float, yawspeed: float):
        if self.control_mode != 'velocity':
            self.set_control_mode('velocity')
        self.target = (float(vx), float(vy), float(vz), float(yawspeed))

    # ---------- 工具函数 ----------
    def get_logger(self):
        return self._logger

    def enu_to_ned(self, x_enu, y_enu, z_enu):
        return y_enu, x_enu, -z_enu

    def ned_to_enu(self, x_ned, y_ned, z_ned):
        return y_ned, x_ned, -z_ned

    def normalize_yaw(self, yaw_diff: float) -> float:
        while yaw_diff > math.pi:
            yaw_diff -= 2 * math.pi
        while yaw_diff < -math.pi:
            yaw_diff += 2 * math.pi
        return abs(yaw_diff)

    def throttle_log(self, interval_sec: float, msg: str, level: str = "info", tag: str = "default"):
        # MAVSDK 版本：直接输出，不做节流（如需可扩展）
        if level == "info":
            self._logger.info(msg)
        elif level == "warn":
            self._logger.warning(msg)
        elif level == "error":
            self._logger.error(msg)

    # ---------- 飞行器命令 ----------
    def arm(self):
        self._logger.info("🔓 Sending ARM command...")
        self._run_async(self.drone.action.arm())
        self._logger.info("✅ Arm command sent")

        if not self.vehicle_local_position_received:
            self._logger.warning("⚠️ Waiting for first local position message...")
        while not self.vehicle_local_position_received:
            time.sleep(0.5)

        with self.lock:
            self.home_position = [
                self.vehicle_local_position_enu.x,
                self.vehicle_local_position_enu.y,
                self.vehicle_local_position_enu.z,
            ]
        self._logger.info(f"🏠 Home position recorded: {self.home_position} (ENU)")

    def disarm(self):
        self._logger.info("🔒 Sending DISARM command...")
        self._run_async(self.drone.action.disarm())
        self._logger.info("✅ Disarm command sent")

    def engage_offboard_mode(self, prewarm_count=10, prewarm_timeout=5.0):
        self._logger.info(f"🔄 Engaging OFFBOARD mode (prewarm: {prewarm_count} msgs or {prewarm_timeout}s)")
        start = time.time()
        while self.offboard_setpoint_counter < prewarm_count and (time.time() - start) < prewarm_timeout:
            time.sleep(0.05)

        if self.offboard_setpoint_counter < prewarm_count:
            self._logger.warning(f"⚠️ Prewarm insufficient: only {self.offboard_setpoint_counter}/{prewarm_count} setpoints sent")
        else:
            self._logger.info(f"✅ Prewarm complete: {self.offboard_setpoint_counter} setpoints sent")

        try:
            self._run_async(self.drone.offboard.start(), timeout=5.0)
            self._logger.info("✅ Switched to OFFBOARD mode!")
        except Exception as e:
            self._logger.warning(f"⚠️ OFFBOARD start issue (may already be active): {e}")

    # ---------- 高层飞行控制 ----------
    def takeoff(self, takeoff_height=2.0, timeout=200.0) -> bool:
        if takeoff_height <= 0:
            self._logger.error("❌ Takeoff height must be positive!")
            return False

        with self.lock:
            home_z = self.home_position[2]
        target_alt = home_z + takeoff_height
        current_heading = self.vehicle_local_position_enu.heading if self.vehicle_local_position_received else 0.0
        self.update_position_setpoint(self.home_position[0], self.home_position[1], target_alt, current_heading)

        self._logger.info(f"🛫 Starting takeoff to {target_alt:.2f} m (from {home_z:.2f} m)")
        start = time.time()
        while time.time() - start < timeout:
            with self.lock:
                current_z = self.vehicle_local_position_enu.z
            remaining = target_alt - current_z
            self.throttle_log(1.0, f"[TAKEOFF] Altitude: {current_z:.2f}/{target_alt:.2f} m, Δ={remaining:.2f} m", tag="takeoff")
            if remaining <= 0.1:
                self._logger.info("✅ Takeoff complete!")
                return True
            time.sleep(0.1)
        self._logger.warning("⚠️ Takeoff timed out!")
        return False

    def simulated_land(self, descent_rate: float = -0.5, ground_tolerance: float = 0.1, timeout: float = 60.0) -> bool:
        if descent_rate >= 0:
            self._logger.error("❌ Descent rate must be negative for landing!")
            return False

        with self.lock:
            if not self.vehicle_local_position_received:
                self._logger.warning("⚠️ No valid position received; cannot land.")
                return False
            cx = self.vehicle_local_position_enu.x
            cy = self.vehicle_local_position_enu.y
            cz = self.vehicle_local_position_enu.z
            ch = self.vehicle_local_position_enu.heading

        self.set_control_mode('velocity')
        self._logger.info(f"🛬 Starting simulated land from altitude {cz:.2f}m with descent rate {descent_rate:.2f} m/s")

        start = time.time()
        last_log = start
        target_z = 0.0
        while time.time() - start < timeout:
            with self.lock:
                current_z = self.vehicle_local_position_enu.z

            remaining_dist = current_z - target_z
            vz = max(descent_rate, -remaining_dist * 2.0)
            self.update_velocity_setpoint(0.0, 0.0, vz, 0.0)

            if time.time() - last_log >= 1.0:
                self.throttle_log(1.0, f"[SIM_LAND] Altitude: {current_z:.2f}m, vz={vz:.2f} m/s", tag="sim_land")
                last_log = time.time()

            if current_z <= ground_tolerance:
                self.update_velocity_setpoint(0.0, 0.0, 0.0, 0.0)
                self._logger.info("✅ Simulated landing complete! Altitude near ground.")
                return True
            time.sleep(0.05)

        self._logger.warning("⚠️ Simulated land timed out!")
        self.update_velocity_setpoint(0.0, 0.0, 0.0, 0.0)
        return False

    def fly_to_trajectory_setpoint(self, x, y, z, yaw, timeout=60.0) -> bool:
        self.update_position_setpoint(x, y, z, yaw)
        self._logger.info(f"✈️ Flying to ENU target: ({x:.2f}, {y:.2f}, {z:.2f}), yaw={math.degrees(yaw):.1f}°")

        start = time.time()
        while time.time() - start < timeout:
            with self.lock:
                cx = self.vehicle_local_position_enu.x
                cy = self.vehicle_local_position_enu.y
                cz = self.vehicle_local_position_enu.z
                ch = self.vehicle_local_position_enu.heading
            dist = math.sqrt((cx - x) ** 2 + (cy - y) ** 2 + (cz - z) ** 2)
            yaw_diff = self.normalize_yaw(ch - yaw)
            self.throttle_log(1.0, f"[FLYTO] Remaining: {dist:.2f} m, yaw diff: {math.degrees(yaw_diff):.1f}°", tag="flyto")
            if dist < DISTANCE_TOLERANCE and yaw_diff < YAW_TOLERANCE:
                self._logger.info("✅ Target reached!")
                return True
            time.sleep(0.1)
        self._logger.warning("⚠️ fly_to_trajectory_setpoint timed out!")
        return False

    def hover(self, duration: float, timeout: float = None) -> bool:
        if duration <= 0:
            self._logger.error("❌ Hover duration must be positive!")
            return False
        if timeout is None:
            timeout = duration + 10.0

        with self.lock:
            if not self.vehicle_local_position_received:
                return False
            cx = self.vehicle_local_position_enu.x
            cy = self.vehicle_local_position_enu.y
            cz = self.vehicle_local_position_enu.z
            ch = self.vehicle_local_position_enu.heading

        self.update_position_setpoint(cx, cy, cz, ch)
        self._logger.info(f"🛸 Hover at ({cx:.2f}, {cy:.2f}, {cz:.2f}) for {duration:.1f}s")

        start = time.time()
        while time.time() - start < timeout:
            if (time.time() - start) >= duration:
                self._logger.info("✅ Hover complete!")
                return True
            time.sleep(0.1)
        self._logger.warning("⚠️ Hover timed out!")
        return False

    def land(self, latitude=float('nan'), longitude=float('nan'), altitude=0.0,
             yaw=float('nan'), abort_alt=0.0, land_mode=0, timeout=60.0) -> bool:
        self._logger.info(f"🛬 Sending LAND command...")
        try:
            self._run_async(self.drone.action.land(), timeout=timeout)
            self._logger.info("✅ Landing command sent")
            return True
        except Exception as e:
            self._logger.error(f"❌ Land failed: {e}")
            return False

    # ---------- 参数修改（占位兼容） ----------
    def set_px4_param(self, param_name: str, value, timeout: float = 2.0) -> bool:
        self._logger.warning(f"⚠️ [PARAM] set_px4_param not implemented in MAVSDK mode ({param_name})")
        return False

    def set_speed_limits_by_param(self, max_horizontal=None, max_vertical_up=None,
                                  max_vertical_down=None, max_yaw_rate=None,
                                  timeout: float = 2.0) -> dict:
        self._logger.warning("⚠️ [PARAM] set_speed_limits_by_param not implemented in MAVSDK mode")
        return {}

    def set_px4_param_mavlink(self, param_name: str, value, timeout: float = 5.0) -> bool:
        self._logger.warning(f"⚠️ [PARAM] set_px4_param_mavlink not implemented in MAVSDK mode ({param_name})")
        return False

    def set_speed_limits_by_param_mavlink(self, max_horizontal=None, max_vertical_up=None,
                                          max_vertical_down=None, max_yaw_rate=None,
                                          timeout: float = 5.0) -> dict:
        self._logger.warning("⚠️ [PARAM] set_speed_limits_by_param_mavlink not implemented in MAVSDK mode")
        return {}

    # ---------- DWA 相关（占位兼容） ----------
    def is_obstacle_ahead(self, safe_dist: float, front_angle) -> bool:
        return False

    def compute_dwa(self, target_enu: list) -> tuple:
        return 0.0, 0.0, 0.0


# ---------------- Vehicle 高层封装 ----------------
class Vehicle:
    """
    高层封装类：隐藏 MAVSDK asyncio 细节，提供同步 Python 控制接口
    兼容 grid_scan.py 的调用方式。
    """

    def __init__(self, system_address=None):
        import os
        if system_address is None:
            system_address = os.environ.get("OFFBOARD_CONNECTION", "serial:///dev/ttyACM0:921600")
        print(f"🌍 Initializing MAVSDK Vehicle (connect={system_address})...")
        self.drone = OffboardControl(system_address=system_address)
        self.executor = None  # 占位兼容，不再使用 ROS2 executor
        self.spin_thread = None

        self.drone.get_logger().info("🌀 Vehicle node spinning in background thread")
        self.drone.heartbeat_thread_start()
        self.drone.engage_offboard_mode()

    def set_px4_param(self, param_name: str, value, timeout: float = 2.0) -> bool:
        return self.drone.set_px4_param(param_name, value, timeout)

    def set_speed_limits_by_param(self, max_horizontal=None, max_vertical_up=None,
                                  max_vertical_down=None, max_yaw_rate=None,
                                  timeout: float = 2.0) -> dict:
        return self.drone.set_speed_limits_by_param(max_horizontal, max_vertical_up, max_vertical_down, max_yaw_rate, timeout)

    def set_px4_param_mavlink(self, param_name: str, value, timeout: float = 5.0) -> bool:
        return self.drone.set_px4_param_mavlink(param_name, value, timeout)

    def set_speed_limits_by_param_mavlink(self, max_horizontal=None, max_vertical_up=None,
                                          max_vertical_down=None, max_yaw_rate=None,
                                          timeout: float = 5.0) -> dict:
        return self.drone.set_speed_limits_by_param_mavlink(max_horizontal, max_vertical_up, max_vertical_down, max_yaw_rate, timeout)

    def close(self):
        self.drone.get_logger().info("🛑 Shutting down Vehicle...")
        self.drone.stop_heartbeat.set()
        if self.drone.heartbeat_thread and self.drone.heartbeat_thread.is_alive():
            self.drone.heartbeat_thread.join(timeout=3.0)
        # 尝试停止 Offboard
        try:
            self.drone._run_async(self.drone.drone.offboard.stop(), timeout=5.0)
        except Exception:
            pass
        # 停止事件循环
        self.drone._loop.call_soon_threadsafe(self.drone._loop.stop)
        if self.drone._thread.is_alive():
            self.drone._thread.join(timeout=3.0)
        print("✅ Vehicle shutdown complete!")

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.close()
