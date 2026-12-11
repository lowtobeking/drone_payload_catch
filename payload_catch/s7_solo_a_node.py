#!/usr/bin/env python3
"""s7_solo_a_node.py —— Stage 5 · S7 单机 A 在线质量辨识、失重前馈脱离与下洗流标定节点（SYSID=1, /fmu）。

严格保留全套安全门禁（不绕过任何安全红线）：
  · 继承 Px4Drone：强制消费 `preflight_check.py` 签发的起飞授权书（TakeoffGate）
    与独立 `safety_supervisor` 租约许可（monitored_drones=[0], require_rc=True, require_battery=True）；
  · 硬件释放严格走 `release_guard` 独立门禁：本节点仅发布 `/payload/release_permit` 与 `/payload/release_at`，
    绝不直连 PWM 驱动舵机；
  · 人工接管不抢回：遥控器一旦切出 Offboard（或拨 Kill Switch），立即停止发送设定点；
  · QGC 断连自动降落、室内围栏、倾角软硬限幅、最大飞行时长兜底。

支持两种论文对照模式与两种飞行轨迹：
  1. mode='noff'（无前馈对照基线）：
       保持 RLS 在线质量辨识记录，但脱扣后不注入 `-m̂g` 失重前馈、不执行前倾脱离；
  2. mode='proposed'（论文 C3 完整方案）：
       实时消费 `/fmu/out/vehicle_thrust_setpoint` 与 `/fmu/out/hover_thrust_estimate` 驱动 `RLSMassEstimator`；
       脱扣瞬间立即注入 `weight_loss_ff_accel_ned(m_hat, m0_kg)` 失重前馈并执行前倾加速拉升脱离（严禁抬头急刹）。
  3. flight_pattern='hover' | 'cruise'：
       - hover：原地起飞稳悬在 target_alt_m，等待 `/s7/release` 触发开爪与脱离；
       - cruise：从起飞点出发按 `cruise_vx_mps` 匀速平飞，用于采不同前飞速度 v_A 下的真实下洗流落点表，
         超过 `cruise_max_dist_m` 自动安全减速悬停。

地面控制话题：
  · `/s7/release`      (std_msgs/Bool=True) : 触发一次经 release_guard 门禁的定时开爪释放
  · `/s7/abort`        (std_msgs/Bool=True) : 取消待发释放并切回原地悬停
  · `/s7/cruise_start` (std_msgs/Bool=True) : 在 cruise 模式下启动定速平飞段
  · `/s7/land`         (std_msgs/Bool=True) : 立即触发平稳 AUTO.LAND

遥测话题（供 rosbag 录制与 extract_s7_bag_to_csv.py / analyze_solo_flight.py 解析）：
  · `/drone_a/s7_state` (std_msgs/String, JSON @ 20 Hz)
"""
from __future__ import annotations

import json
import math
import time
from typing import Optional

import numpy as np
import rclpy
from px4_msgs.msg import BatteryStatus, HoverThrustEstimate, SensorCombined, VehicleThrustSetpoint
from std_msgs.msg import Bool, Float64, String

from .mass_estimator import RLSMassEstimator, weight_loss_ff_accel_ned
from .px4_iface import Px4Drone, qos_in, topic_for

G = 9.81


class S7SoloANode(Px4Drone):
    def __init__(self):
        super().__init__('s7_solo_a', default_id=0, control_hz=50.0, px4_version='1.16', auto_arm=False)

        # ── S7 任务与飞行参数 ──
        self.declare_parameter('mode', 'proposed')              # 'noff' | 'proposed'
        self.declare_parameter('flight_pattern', 'hover')       # 'hover' | 'cruise'
        self.declare_parameter('target_alt_m', 0.60)            # 目标高度 (m，正值向上)
        self.declare_parameter('max_climb_speed', 0.35)         # 爬升限速 (m/s)
        self.declare_parameter('max_xy_speed', 1.20)            # 水平限速 (m/s)
        self.declare_parameter('kp_xy', 1.2)
        self.declare_parameter('kp_z', 1.8)
        self.declare_parameter('hover_tol_m', 0.12)             # 到达目标高度判定误差 (m)
        self.declare_parameter('hover_settle_s', 1.0)           # 稳悬确认时长 (s)
        self.declare_parameter('max_flight_s', 180.0)           # 最长飞行保护 (s)
        self.declare_parameter('land_on_gcs_loss', True)        # QGC 断连自动降落

        # ── C3 RLS 在线质量辨识参数 ──
        self.declare_parameter('m0_kg', 2.0)                    # A 机空载起飞质量 (kg)
        self.declare_parameter('payload_mass_init', 0.20)       # RLS 初始猜测 (kg)
        self.declare_parameter('hover_throttle_empty', 0.45)    # 标定空载悬停归一化油门
        self.declare_parameter('thrust_exponent', 1.0)          # 推力-油门指数 (PX4 线性化推力模型默认 1.0)
        self.declare_parameter('hover_power_empty_w', 281.5)    # 实测空载悬停电功率基准 P_0 (W)
        self.declare_parameter('power_thrust_exp', 0.6667)      # 动量理论 T ∝ P^(2/3)
        self.declare_parameter('rls_forgetting', 0.96)
        self.declare_parameter('rls_min_samples', 12)
        self.declare_parameter('use_hover_thrust_est', False)   # True 用 hover_thrust_estimate；False 用实时 thrust_setpoint

        # ── 释放、失重前馈与前倾脱离参数 ──
        self.declare_parameter('release_delay_s', 0.8106)       # S4 实测 360° 舵机脱扣延迟均值 (s)
        self.declare_parameter('release_lead_margin_s', 0.25)   # 发给 release_guard 的额外提前裕度 (s)
        self.declare_parameter('weight_loss_ff_s', 0.35)        # 失重前馈注入时长 (s)
        self.declare_parameter('escape_enable', True)           # proposed 模式下是否执行前倾加速拉升脱离
        self.declare_parameter('escape_speed_xy', 1.0)          # 室内安全前倾脱离水平速度 (m/s)
        self.declare_parameter('escape_climb_vz', 0.45)         # 室内安全脱离爬升速度 (m/s)
        self.declare_parameter('escape_duration_s', 0.90)       # 脱离段时长 (s)，受室内围栏约束
        self.declare_parameter('escape_max_alt_m', 3.40)        # 脱离最大允许高度 (m)

        # ── 平飞下洗流标定参数（flight_pattern='cruise'）──
        self.declare_parameter('cruise_vx_mps', 0.60)           # 平飞目标前向速度 (m/s, 沿 NED +X 或机头方向)
        self.declare_parameter('cruise_max_dist_m', 2.40)       # 单程最大安全前飞距离 (m)

        self.s7_mode = str(self.get_parameter('mode').value).strip().lower()
        if self.s7_mode not in ('noff', 'proposed'):
            raise ValueError(f"unsupported s7 mode: {self.s7_mode!r} (expected 'noff' or 'proposed')")
        self.flight_pattern = str(self.get_parameter('flight_pattern').value).strip().lower()
        if self.flight_pattern not in ('hover', 'cruise'):
            raise ValueError(f"unsupported flight_pattern: {self.flight_pattern!r}")

        self.target_alt_m = float(self.get_parameter('target_alt_m').value)
        self.max_climb_speed = float(self.get_parameter('max_climb_speed').value)
        self.max_xy_speed = float(self.get_parameter('max_xy_speed').value)
        self.kp_xy = float(self.get_parameter('kp_xy').value)
        self.kp_z = float(self.get_parameter('kp_z').value)
        self.hover_tol_m = float(self.get_parameter('hover_tol_m').value)
        self.hover_settle_s = float(self.get_parameter('hover_settle_s').value)
        self.max_flight_s = float(self.get_parameter('max_flight_s').value)
        self.land_on_gcs_loss = bool(self.get_parameter('land_on_gcs_loss').value)

        self.m0_kg = float(self.get_parameter('m0_kg').value)
        self.hover_throttle_empty = float(self.get_parameter('hover_throttle_empty').value)
        self.thrust_exponent = float(self.get_parameter('thrust_exponent').value)
        self.hover_power_empty_w = float(self.get_parameter('hover_power_empty_w').value)
        self.power_thrust_exp = float(self.get_parameter('power_thrust_exp').value)
        self.use_hover_thrust_est = bool(self.get_parameter('use_hover_thrust_est').value)
        self._mass_est = RLSMassEstimator(
            m0_kg=self.m0_kg,
            forgetting=float(self.get_parameter('rls_forgetting').value),
            init_m_hat=float(self.get_parameter('payload_mass_init').value),
            min_samples=int(self.get_parameter('rls_min_samples').value),
        )

        self.release_delay_s = float(self.get_parameter('release_delay_s').value)
        self.release_lead_margin_s = float(self.get_parameter('release_lead_margin_s').value)
        self.weight_loss_ff_s = float(self.get_parameter('weight_loss_ff_s').value)
        self.escape_enable = bool(self.get_parameter('escape_enable').value)
        self.escape_speed_xy = float(self.get_parameter('escape_speed_xy').value)
        self.escape_climb_vz = float(self.get_parameter('escape_climb_vz').value)
        self.escape_duration_s = float(self.get_parameter('escape_duration_s').value)
        self.escape_max_alt_m = float(self.get_parameter('escape_max_alt_m').value)

        self.cruise_vx_mps = float(self.get_parameter('cruise_vx_mps').value)
        self.cruise_max_dist_m = float(self.get_parameter('cruise_max_dist_m').value)

        # ── 运行态 ──
        self.phase = 'WAIT_POSE'
        self._home_xy: Optional[np.ndarray] = None
        self._home_yaw: float = 0.0
        self._hold_xy: Optional[np.ndarray] = None
        self._flight_t0: Optional[float] = None
        self._settle_t0: Optional[float] = None
        self._cruise_active = False

        # 推力 / IMU 观测
        self._thrust_sp_u: float = float('nan')
        self._thrust_sp_t: float = 0.0
        self._hover_thr_est: float = float('nan')
        self._hover_thr_valid: bool = False
        self._batt_power_w: float = float('nan')
        self._batt_power_t: float = 0.0
        self._imu_az: float = -G
        self._prev_vz: Optional[float] = None
        self._prev_vz_t: Optional[float] = None
        self._est_az_ned: float = 0.0

        # 释放与脱离状态
        self._release_scheduled = False
        self._release_at_ros: Optional[float] = None
        self._released = False
        self._released_t_mono: Optional[float] = None
        self._release_snapshot: Optional[dict] = None
        self._frozen_m_hat: Optional[float] = None
        self._state_pub_t: float = 0.0

        # ── PX4 推力与 IMU 订阅 ──
        self.create_subscription(
            VehicleThrustSetpoint,
            topic_for(self.drone_id, 'out/vehicle_thrust_setpoint'),
            self._cb_thrust_sp,
            qos_in(),
        )
        self.create_subscription(
            HoverThrustEstimate,
            topic_for(self.drone_id, 'out/hover_thrust_estimate'),
            self._cb_hover_thr,
            qos_in(),
        )
        self.create_subscription(
            SensorCombined,
            topic_for(self.drone_id, 'out/sensor_combined'),
            self._cb_imu,
            qos_in(),
        )
        self.create_subscription(
            BatteryStatus,
            topic_for(self.drone_id, 'out/battery_status'),
            self._cb_batt_power,
            qos_in(),
        )

        # ── 释放门禁发布与回调（严格走 release_guard）──
        self.pub_release_at = self.create_publisher(Float64, '/payload/release_at', 10)
        self.pub_release_abort = self.create_publisher(Bool, '/payload/release_abort', 10)
        self.create_subscription(Bool, '/payload/released', self._cb_released, 10)
        self.create_subscription(String, '/payload/release_action_complete', self._cb_action_complete, 10)

        # ── 地面控制话题与状态广播 ──
        self.create_subscription(Bool, '/s7/release', self._cb_cmd_release, 10)
        self.create_subscription(Bool, '/s7/abort', self._cb_cmd_abort, 10)
        self.create_subscription(Bool, '/s7/cruise_start', self._cb_cmd_cruise_start, 10)
        self.create_subscription(Bool, '/s7/land', self._cb_cmd_land, 10)
        self.pub_state = self.create_publisher(String, '/drone_a/s7_state', 10)

        self.get_logger().info(
            f'A(S7) 节点已初始化: mode={self.s7_mode}, pattern={self.flight_pattern}, '
            f'target_alt={self.target_alt_m:.2f}m, m0={self.m0_kg:.2f}kg, '
            f'p_hover_empty={self.hover_power_empty_w:.1f}W, tau_servo={self.release_delay_s:.4f}s'
        )

    def _cb_batt_power(self, msg: BatteryStatus):
        v = float(msg.voltage_v)
        i = float(msg.current_a)
        if math.isfinite(v) and math.isfinite(i) and v > 5.0 and i > 1.0:
            self._batt_power_w = v * i
            self._batt_power_t = time.monotonic()

    def _cb_thrust_sp(self, msg: VehicleThrustSetpoint):
        u = float(-msg.xyz[2])
        if math.isfinite(u) and 0.0 < u <= 1.2:
            self._thrust_sp_u = u
            self._thrust_sp_t = time.monotonic()

    def _cb_hover_thr(self, msg: HoverThrustEstimate):
        val = float(msg.hover_thrust)
        if math.isfinite(val) and 0.05 < val < 0.95:
            self._hover_thr_est = val
            self._hover_thr_valid = bool(msg.valid)

    def _cb_imu(self, msg: SensorCombined):
        az = float(msg.accelerometer_m_s2[2])
        if math.isfinite(az):
            self._imu_az = az

    def _cb_cmd_land(self, msg: Bool):
        if bool(msg.data):
            self.get_logger().warn('A(S7): 收到 /s7/land → 平稳降落')
            self.phase = 'LAND'
            self.publish_release_permit(False)
            self.land()

    def _cb_cmd_abort(self, msg: Bool):
        if bool(msg.data):
            self.get_logger().warn('A(S7): 收到 /s7/abort → 取消释放并切回悬停')
            self._release_scheduled = False
            self._release_at_ros = None
            self._cruise_active = False
            self.publish_release_permit(False)
            self.pub_release_abort.publish(Bool(data=True))
            if self.phase in ('RELEASE_WAIT', 'CRUISE', 'ESCAPE'):
                self._hold_xy = self.pos_world[:2].copy()
                self.phase = 'HOVER_READY'

    def _cb_cmd_cruise_start(self, msg: Bool):
        if bool(msg.data) and self.phase == 'HOVER_READY':
            self._cruise_active = True
            self.phase = 'CRUISE'
            self.get_logger().warn(
                f'A(S7): 启动平飞段 vx={self.cruise_vx_mps:.2f} m/s (最大前飞距离 {self.cruise_max_dist_m:.2f} m)'
            )

    def _cb_cmd_release(self, msg: Bool):
        if not bool(msg.data):
            return
        if self._release_scheduled or self._released:
            self.get_logger().warn('A(S7): 已安排或已完成释放，忽略重复 /s7/release')
            return
        if self.phase not in ('HOVER_READY', 'CRUISE'):
            self.get_logger().warn(f'A(S7): 当前 phase={self.phase}，尚未稳悬就绪，拒绝 /s7/release')
            return
        now_ros = self.get_clock().now().nanoseconds * 1e-9
        lead_s = self.release_delay_s + max(0.15, self.release_lead_margin_s)
        t_rel = now_ros + lead_s
        self._release_scheduled = True
        self._release_at_ros = t_rel
        self._frozen_m_hat = self._mass_est.m_hat
        self.publish_release_permit(True)
        self.pub_release_at.publish(Float64(data=float(t_rel)))
        if self.phase == 'HOVER_READY':
            self.phase = 'RELEASE_WAIT'
        self.get_logger().warn(
            f'A(S7): 已向 release_guard 提交定时释放 release_at={t_rel:.3f}s '
            f'(lead={lead_s:.3f}s, m_hat={self._frozen_m_hat*1000.0:.1f}g)'
        )

    def _mark_detached(self, source: str):
        if self._released:
            return
        now_mono = time.monotonic()
        self._released = True
        self._released_t_mono = now_mono
        self._release_scheduled = False
        self.publish_release_permit(False)
        if self._frozen_m_hat is None:
            self._frozen_m_hat = self._mass_est.m_hat
        self._release_snapshot = {
            'source': source,
            'x_ned': round(float(self.pos_world[0]), 4),
            'y_ned': round(float(self.pos_world[1]), 4),
            'z_ned': round(float(self.pos_world[2]), 4),
            'vx_ned': round(float(self.vel[0]), 4),
            'vy_ned': round(float(self.vel[1]), 4),
            'vz_ned': round(float(self.vel[2]), 4),
            'm_hat_kg': round(float(self._frozen_m_hat), 4),
        }
        self._hold_xy = self.pos_world[:2].copy()
        if self.s7_mode == 'proposed' and self.escape_enable:
            self.phase = 'ESCAPE'
            self.get_logger().warn(
                f'A(S7): 检测到脱扣({source}) m_hat={self._frozen_m_hat*1000.0:.1f}g → '
                f'注入 -m̂g 失重前馈并前倾拉升脱离'
            )
        else:
            self.phase = 'POST_RELEASE_HOLD'
            self.get_logger().warn(
                f'A(S7): 检测到脱扣({source}) m_hat={self._frozen_m_hat*1000.0:.1f}g → '
                f'mode={self.s7_mode} 保持原位悬停观测超调'
            )

    def _cb_released(self, msg: Bool):
        if bool(msg.data):
            self._mark_detached('sensor_released')

    def _cb_action_complete(self, msg: String):
        try:
            d = json.loads(msg.data)
            if d.get('ok') is True:
                self._mark_detached('servo_action_complete')
        except Exception:
            pass

    def _update_rls(self, now_mono: float):
        # 仅在空中且未脱扣时更新 RLS 载荷质量辨识
        if self._released or self.phase in ('WAIT_POSE', 'LAND', 'ESCAPE', 'POST_RELEASE_HOLD'):
            return
        vz = float(self.vel[2])
        if self._prev_vz is not None and self._prev_vz_t is not None:
            dt = now_mono - self._prev_vz_t
            if 0.005 <= dt <= 0.25:
                az_raw = (vz - self._prev_vz) / dt
                self._est_az_ned = 0.7 * self._est_az_ned + 0.3 * max(-8.0, min(8.0, az_raw))
        self._prev_vz = vz
        self._prev_vz_t = now_mono

        u_obs = float('nan')
        if self.use_hover_thrust_est and self._hover_thr_valid:
            u_obs = self._hover_thr_est
        elif (now_mono - self._thrust_sp_t) <= 0.15 and math.isfinite(self._thrust_sp_u):
            u_obs = self._thrust_sp_u
        elif self._hover_thr_valid:
            u_obs = self._hover_thr_est

        if float(-self.pos_world[2]) < 0.25:
            return

        if math.isfinite(u_obs) and u_obs > 0.05:
            self._mass_est.update_from_hover_throttle(
                throttle_norm=u_obs,
                hover_throttle_empty=self.hover_throttle_empty,
                accel_ned_z=self._est_az_ned,
                roll_rad=self._roll,
                pitch_rad=self._pitch,
                thrust_exponent=self.thrust_exponent,
            )
        elif (
            (now_mono - self._batt_power_t) <= 0.25
            and math.isfinite(self._batt_power_w)
            and self._batt_power_w > 50.0
            and self.hover_power_empty_w > 50.0
        ):
            # 动量理论推力映射：T = M_0 * g * (P / P_0)^(2/3)
            ratio = self._batt_power_w / self.hover_power_empty_w
            thrust_n = self.m0_kg * G * (ratio ** self.power_thrust_exp)
            self._mass_est.update(
                thrust_n=thrust_n,
                accel_ned_z=self._est_az_ned,
                roll_rad=self._roll,
                pitch_rad=self._pitch,
            )

    def _publish_s7_state(self, now_mono: float, az_ff_ned: float):
        if now_mono - self._state_pub_t < 0.05:  # 20 Hz
            return
        self._state_pub_t = now_mono
        payload = {
            'phase': self.phase,
            'mode': self.s7_mode,
            'pattern': self.flight_pattern,
            'alt_m': round(float(-self.pos_world[2]), 4),
            'z_ned': round(float(self.pos_world[2]), 4),
            'vx_ned': round(float(self.vel[0]), 4),
            'vy_ned': round(float(self.vel[1]), 4),
            'vz_ned': round(float(self.vel[2]), 4),
            'roll_deg': round(math.degrees(self._roll), 3),
            'pitch_deg': round(math.degrees(self._pitch), 3),
            'thrust_u': round(self._thrust_sp_u, 4) if math.isfinite(self._thrust_sp_u) else None,
            'hover_thr_est': round(self._hover_thr_est, 4) if math.isfinite(self._hover_thr_est) else None,
            'batt_power_w': round(self._batt_power_w, 2) if math.isfinite(self._batt_power_w) else None,
            'm_hat_kg': round(float(self._mass_est.m_hat), 4),
            'rls_p': round(float(self._mass_est.P), 5),
            'rls_n': int(self._mass_est.n_samples),
            'rls_converged': bool(self._mass_est.converged),
            'release_scheduled': bool(self._release_scheduled),
            'released': bool(self._released),
            'ff_enabled': bool(self.s7_mode == 'proposed'),
            'az_ff_ned': round(float(az_ff_ned), 4),
            'imu_az': round(float(self._imu_az), 3),
            'release_snapshot': self._release_snapshot,
        }
        self.pub_state.publish(String(data=json.dumps(payload, separators=(',', ':'))))

    def control(self):
        now = time.monotonic()
        if not self._lpos_valid:
            return

        if self._home_xy is None:
            self._home_xy = self.pos_world[:2].copy()
            self._hold_xy = self._home_xy.copy()
            self._home_yaw = float(self.yaw)
            self._flight_t0 = now
            self.phase = 'TAKEOFF'
            self.get_logger().warn(
                f'A(S7): 锁定起飞点 xy=({self._home_xy[0]:.3f}, {self._home_xy[1]:.3f}) '
                f'yaw={math.degrees(self._home_yaw):.1f}° → 爬升目标高度 {self.target_alt_m:.2f}m'
            )

        if self.land_on_gcs_loss and self.gcs_connection_lost and self.phase != 'LAND':
            self.get_logger().error('A(S7): ⚠️ 检测到 QGC 断连 → 立即取消释放并平稳降落')
            self.phase = 'LAND'
            self.publish_release_permit(False)
            self.land()
            self._publish_s7_state(now, 0.0)
            return

        if self._flight_t0 is not None and (now - self._flight_t0) >= self.max_flight_s and self.phase != 'LAND':
            self.get_logger().warn(f'A(S7): 达到最大飞行时长 {self.max_flight_s:.0f}s → 自动平稳降落')
            self.phase = 'LAND'
            self.publish_release_permit(False)
            self.land()
            self._publish_s7_state(now, 0.0)
            return

        # 持续刷新释放许可心跳（仅在等待 release_guard 触发期间置 True）
        self.publish_release_permit(bool(self._release_scheduled and not self._released))

        # 更新 RLS 在线质量辨识
        self._update_rls(now)

        # 若无硬件微动/舵机回执（例如 timed 模式下仅按计划脱扣时刻同步前馈），到时自动触发脱扣转换
        if self._release_scheduled and self._release_at_ros is not None and not self._released:
            now_ros = self.get_clock().now().nanoseconds * 1e-9
            if now_ros >= self._release_at_ros:
                self._mark_detached('planned_release_time')

        alt_m = float(-self.pos_world[2])
        az_ff_ned = 0.0

        # ── 1) TAKEOFF ──
        if self.phase == 'TAKEOFF':
            ex = float(self._home_xy[0] - self.pos_world[0])
            ey = float(self._home_xy[1] - self.pos_world[1])
            ez = float(-self.target_alt_m - self.pos_world[2])  # NED
            vx = max(-self.max_xy_speed, min(self.max_xy_speed, self.kp_xy * ex))
            vy = max(-self.max_xy_speed, min(self.max_xy_speed, self.kp_xy * ey))
            vz = max(-self.max_climb_speed, min(self.max_climb_speed, self.kp_z * ez))
            self.publish_velocity([vx, vy, vz], yaw=self._home_yaw)
            if abs(alt_m - self.target_alt_m) <= self.hover_tol_m:
                if self._settle_t0 is None:
                    self._settle_t0 = now
                elif (now - self._settle_t0) >= self.hover_settle_s:
                    self.phase = 'HOVER_READY'
                    self._hold_xy = self._home_xy.copy()
                    self.get_logger().warn(
                        f'A(S7): ✅ HOVER_READY (alt={alt_m:.2f}m, m_hat={self._mass_est.m_hat*1000.0:.1f}g) '
                        f'— 可发 /s7/release 或 /s7/cruise_start'
                    )
            else:
                self._settle_t0 = None

        # ── 2) HOVER_READY / RELEASE_WAIT ──
        elif self.phase in ('HOVER_READY', 'RELEASE_WAIT'):
            ref_xy = self._hold_xy if self._hold_xy is not None else self._home_xy
            ex = float(ref_xy[0] - self.pos_world[0])
            ey = float(ref_xy[1] - self.pos_world[1])
            ez = float(-self.target_alt_m - self.pos_world[2])
            vx = max(-self.max_xy_speed, min(self.max_xy_speed, self.kp_xy * ex))
            vy = max(-self.max_xy_speed, min(self.max_xy_speed, self.kp_xy * ey))
            vz = max(-self.max_climb_speed, min(self.max_climb_speed, self.kp_z * ez))
            self.publish_velocity([vx, vy, vz], yaw=self._home_yaw)

        # ── 3) CRUISE（定速平飞采下洗流标定）──
        elif self.phase == 'CRUISE':
            fwd = np.array([math.cos(self._home_yaw), math.sin(self._home_yaw)], dtype=float)
            rel_xy = self.pos_world[:2] - self._home_xy
            along = float(np.dot(rel_xy, fwd))
            if along >= self.cruise_max_dist_m:
                self._cruise_active = False
                self._hold_xy = self.pos_world[:2].copy()
                self.phase = 'HOVER_READY'
                self.get_logger().warn(f'A(S7): 到达平飞最大安全距离 {along:.2f}m → 自动平稳悬停')
                self.publish_velocity([0.0, 0.0, 0.0], yaw=self._home_yaw)
            else:
                # 沿机头方向匀速前飞，横向纠偏回到起飞航线
                lat_vec = rel_xy - along * fwd
                v_xy = fwd * self.cruise_vx_mps - self.kp_xy * lat_vec
                spd = float(np.linalg.norm(v_xy))
                if spd > self.max_xy_speed > 1e-6:
                    v_xy = v_xy * (self.max_xy_speed / spd)
                ez = float(-self.target_alt_m - self.pos_world[2])
                vz = max(-self.max_climb_speed, min(self.max_climb_speed, self.kp_z * ez))
                self.publish_velocity([float(v_xy[0]), float(v_xy[1]), vz], yaw=self._home_yaw)

        # ── 4) ESCAPE（proposed 模式：-m̂g 失重前馈 + 前倾加速拉升脱离）──
        elif self.phase == 'ESCAPE':
            dt_rel = now - (self._released_t_mono or now)
            m_use = self._frozen_m_hat if self._frozen_m_hat is not None else self._mass_est.m_hat
            acc_ff = None
            if dt_rel <= self.weight_loss_ff_s:
                acc_ff = weight_loss_ff_accel_ned(m_use, self.m0_kg)
                az_ff_ned = float(acc_ff[2])
            if dt_rel <= self.escape_duration_s:
                fwd = np.array([math.cos(self._home_yaw), math.sin(self._home_yaw)], dtype=float)
                v_xy = fwd * self.escape_speed_xy
                vz = -abs(self.escape_climb_vz) if alt_m < self.escape_max_alt_m else 0.0
                self.publish_velocity([float(v_xy[0]), float(v_xy[1]), vz], yaw=self._home_yaw, acc_ff=acc_ff)
            else:
                self._hold_xy = self.pos_world[:2].copy()
                self.phase = 'POST_RELEASE_HOLD'
                self.get_logger().warn(f'A(S7): 前倾脱离完成 (alt={alt_m:.2f}m) → 悬停等待 /s7/land')
                self.publish_velocity([0.0, 0.0, 0.0], yaw=self._home_yaw)

        # ── 5) POST_RELEASE_HOLD ──
        elif self.phase == 'POST_RELEASE_HOLD':
            dt_rel = now - (self._released_t_mono or now)
            m_use = self._frozen_m_hat if self._frozen_m_hat is not None else self._mass_est.m_hat
            acc_ff = None
            if self.s7_mode == 'proposed' and dt_rel <= self.weight_loss_ff_s:
                acc_ff = weight_loss_ff_accel_ned(m_use, self.m0_kg)
                az_ff_ned = float(acc_ff[2])
            ref_xy = self._hold_xy if self._hold_xy is not None else self._home_xy
            ex = float(ref_xy[0] - self.pos_world[0])
            ey = float(ref_xy[1] - self.pos_world[1])
            ez = float(-self.target_alt_m - self.pos_world[2])
            vx = max(-self.max_xy_speed, min(self.max_xy_speed, self.kp_xy * ex))
            vy = max(-self.max_xy_speed, min(self.max_xy_speed, self.kp_xy * ey))
            vz = max(-self.max_climb_speed, min(self.max_climb_speed, self.kp_z * ez))
            self.publish_velocity([vx, vy, vz], yaw=self._home_yaw, acc_ff=acc_ff)

        elif self.phase == 'LAND':
            self.land()

        self._publish_s7_state(now, az_ff_ned)


def main(args=None):
    rclpy.init(args=args)
    node = S7SoloANode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
