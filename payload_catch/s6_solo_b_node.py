#!/usr/bin/env python3
"""s6_solo_b_node.py —— Stage 5 · S6 单机 B 软网接载自主悬停/导纳节点（SYSID=2, /px4_1/fmu）。

严格保留全套安全门禁（不绕过任何安全红线）：
  · 继承 Px4Drone：强制消费 `preflight_check.py` 签发的起飞授权书（TakeoffGate）
    与独立 `safety_supervisor` 租约许可（monitored_drones=[1], require_rc=True）；
  · 人工接管不抢回：遥控器一旦切出 Offboard（或拨 Kill Switch），立即停止发送设定点；
  · 室内安全围栏、倾角软硬限幅、最大飞行时长自动降落保护。

支持两种论文对照模式（对应 Fig. 5c 与表 V）：
  1. mode='noff'（S6-1 无前馈基线）：
       原地垂直起飞到 target_alt_m（默认 1.20 m），纯位置/速度悬停（acc_ff=None），
       同时记录高频 IMU 触网冲击事件，用于采集无前馈基线掉高与恢复时间；
  2. mode='proposed'（S6-2 论文软接导纳 + +m̂g 前馈 + 可选温和下潜）：
       悬停就绪后实时监测 `/px4_1/fmu/out/sensor_combined` 垂向冲击与下坠速度，
       触网瞬间立即激活 C4 软接导纳 `compute_admittance_vz` 与稳态 `+\hat{m}_p g` 推力前馈；
       同时支持 `/s6/dive` 触发一次受高度底线保护的温和下潜（a_dive=1.6 m/s², z >= z_min_safe）。

控制话题（地面操作）：
  · `/s6/land`        (std_msgs/Bool=True)    : 立即触发平稳 AUTO.LAND
  · `/s6/reset_catch` (std_msgs/Bool=True)    : 清除触网锁存/前馈（取下载荷或准备下一次抛投）
  · `/s6/contact`     (std_msgs/Bool=True)    : 外部/人工触发触网软接导纳（用于无传感器调试）
  · `/s6/dive`        (std_msgs/Float64)      : 触发温和下潜，data=延迟秒数（0 表示立即下潜）

遥测话题（供 rosbag 录制与 analyze_solo_flight.py 解析）：
  · `/drone_b/catch_state` (std_msgs/String, JSON)
  · `/payload/contact`     (std_msgs/Bool)
"""
from __future__ import annotations

import json
import math
import time
from typing import Optional

import numpy as np
import rclpy
from px4_msgs.msg import SensorCombined
from std_msgs.msg import Bool, Float64, String

from .mass_estimator import compute_admittance_vz
from .px4_iface import Px4Drone, qos_in, topic_for

G = 9.81


class S6SoloBNode(Px4Drone):
    def __init__(self):
        super().__init__('s6_solo_b', default_id=1, control_hz=50.0, px4_version='1.16', auto_arm=True)

        # ── S6 任务参数 ──
        self.declare_parameter('mode', 'noff')                 # 'noff' | 'proposed'
        self.declare_parameter('target_alt_m', 0.40)           # 悬停目标高度 (m，正值向上)
        self.declare_parameter('max_climb_speed', 0.35)        # 起飞爬升速度上限 (m/s)
        self.declare_parameter('max_xy_speed', 0.60)           # 水平纠偏速度上限 (m/s)
        self.declare_parameter('kp_xy', 1.2)
        self.declare_parameter('kp_z', 1.4)
        self.declare_parameter('hover_tol_m', 0.12)            # 判定进入悬停就绪的高度误差 (m)
        self.declare_parameter('hover_settle_s', 1.0)          # 稳悬确认时长 (s)
        self.declare_parameter('max_flight_s', 180.0)          # 单次最长飞行保护 (s)
        self.declare_parameter('land_on_gcs_loss', True)       # QGC 断连自动停止任务并降落

        # ── C4 软接导纳 + 前馈参数（mode='proposed' 生效）──
        self.declare_parameter('m0_kg', 2.0)                   # B 机空载质量 (kg)
        self.declare_parameter('m_hat_prior', 0.20)            # 先验载荷质量 (kg)
        self.declare_parameter('contact_imu_thresh', 8.0)      # |az_imu + g| 冲击阈值 (m/s²)，避开悬停 3.5-5.1 m/s² 常态振动
        self.declare_parameter('contact_vz_thresh', 0.22)      # 悬停下坠速度阈值 (m/s, NED +z)
        self.declare_parameter('contact_cooldown_s', 2.0)      # 连续两次触网事件最小间隔 (s)
        self.declare_parameter('a_dive', 1.6)                  # 温和下潜加速度 (m/s²)
        self.declare_parameter('dive_duration_s', 0.45)        # 温和下潜持续时长 (s)
        self.declare_parameter('dive_min_alt_m', 0.30)         # 下潜绝对高度底线 (m)

        self.s6_mode = str(self.get_parameter('mode').value).strip().lower()
        if self.s6_mode not in ('noff', 'proposed'):
            raise ValueError(f"unsupported s6 mode: {self.s6_mode!r} (expected 'noff' or 'proposed')")
        self.target_alt_m = float(self.get_parameter('target_alt_m').value)
        if not (0.35 <= self.target_alt_m <= 2.20):
            raise ValueError(f"target_alt_m={self.target_alt_m} out of safe indoor range [0.35, 2.20]")
        self.max_climb_speed = float(self.get_parameter('max_climb_speed').value)
        self.max_xy_speed = float(self.get_parameter('max_xy_speed').value)
        self.kp_xy = float(self.get_parameter('kp_xy').value)
        self.kp_z = float(self.get_parameter('kp_z').value)
        self.hover_tol_m = float(self.get_parameter('hover_tol_m').value)
        self.hover_settle_s = float(self.get_parameter('hover_settle_s').value)
        self.max_flight_s = float(self.get_parameter('max_flight_s').value)
        self.land_on_gcs_loss = bool(self.get_parameter('land_on_gcs_loss').value)

        self.m0_kg = float(self.get_parameter('m0_kg').value)
        self.m_hat_prior = float(self.get_parameter('m_hat_prior').value)
        self.contact_imu_thresh = float(self.get_parameter('contact_imu_thresh').value)
        self.contact_vz_thresh = float(self.get_parameter('contact_vz_thresh').value)
        self.contact_cooldown_s = float(self.get_parameter('contact_cooldown_s').value)
        self.a_dive = float(self.get_parameter('a_dive').value)
        self.dive_duration_s = float(self.get_parameter('dive_duration_s').value)
        self.dive_min_alt_m = float(self.get_parameter('dive_min_alt_m').value)

        # ── 运行态 ──
        self.phase = 'INIT'
        self._home_xy: Optional[np.ndarray] = None
        self._home_yaw: float = 0.0
        self._flight_t0: Optional[float] = None
        self._hover_since: Optional[float] = None
        self._last_log_t: float = -1e9
        self._state_pub_t: float = -1e9

        # IMU 与触网检测状态
        self._imu_az: float = -G
        self._imu_az_dev: float = 0.0
        self._imu_t: float = -1e9
        self._contact_latched: bool = False
        self._contact_t: float = -1e9
        self._contact_count: int = 0
        self._ext_contact_req: bool = False

        # 温和下潜触发状态
        self._dive_trigger_at: Optional[float] = None
        self._dive_started_at: Optional[float] = None
        self._dive_start_alt_m: float = self.target_alt_m

        # ── 订阅与发布 ──
        self.create_subscription(
            SensorCombined,
            topic_for(self.drone_id, 'out/sensor_combined'),
            self._cb_imu,
            qos_in(),
        )
        self.create_subscription(Bool, '/s6/land', self._cb_land, 10)
        self.create_subscription(Bool, '/s6/reset_catch', self._cb_reset_catch, 10)
        self.create_subscription(Bool, '/s6/contact', self._cb_ext_contact, 10)
        self.create_subscription(Float64, '/s6/dive', self._cb_dive, 10)

        self.pub_state = self.create_publisher(String, '/drone_b/catch_state', 10)
        self.pub_contact = self.create_publisher(Bool, '/payload/contact', 10)

        self.get_logger().warn(
            f'B(S6): 初始化完成 mode={self.s6_mode} target_alt={self.target_alt_m:.2f}m '
            f'm_hat={self.m_hat_prior:.3f}kg m0={self.m0_kg:.2f}kg (等待 TakeoffGate & safety_supervisor 放行)'
        )

    def _cb_imu(self, msg: SensorCombined):
        az = float(msg.accelerometer_m_s2[2])
        if math.isfinite(az):
            self._imu_az = az
            # 悬停平稳时体轴 NED z 加速度 ≈ -g；向下冲击瞬间 Δa_z 显著偏离 -g
            self._imu_az_dev = abs(az + G)
            self._imu_t = time.monotonic()

    def _cb_land(self, msg: Bool):
        if bool(msg.data):
            self.get_logger().warn('B(S6): 收到 /s6/land 指令 → 平稳着陆')
            self.phase = 'LAND'
            self.land()

    def _cb_reset_catch(self, msg: Bool):
        if bool(msg.data):
            self._contact_latched = False
            self._dive_trigger_at = None
            self._dive_started_at = None
            if self.phase in ('CAUGHT_HOLD', 'DIVE'):
                self.phase = 'HOVER_READY'
            self.get_logger().warn('B(S6): 收到 /s6/reset_catch → 已复位触网锁存，准备下一次抛投')

    def _cb_ext_contact(self, msg: Bool):
        if bool(msg.data):
            self._ext_contact_req = True

    def _cb_dive(self, msg: Float64):
        delay_s = max(0.0, min(5.0, float(msg.data)))
        if self.target_alt_m <= 0.55:
            self.get_logger().warn(f'B(S6): 低空安全保护（target_alt={self.target_alt_m:.2f}m ≤ 0.55m），拒绝 /s6/dive 下潜请求')
            return
        if self.phase not in ('HOVER_READY', 'CAUGHT_HOLD'):
            self.get_logger().warn(f'B(S6): 当前 phase={self.phase}，忽略 /s6/dive 请求')
            return
        self._contact_latched = False
        self._dive_trigger_at = time.monotonic() + delay_s
        self._dive_started_at = None
        self.get_logger().warn(
            f'B(S6): 收到 /s6/dive 请求，{delay_s:.2f}s 后执行温和下潜 '
            f'(a_dive={self.a_dive:.2f} m/s², 底线 {self.dive_min_alt_m:.2f} m)'
        )

    def _publish_s6_state(self, now_mono: float, az_ff_ned: float):
        if now_mono - self._state_pub_t < 0.05:  # 20 Hz
            return
        self._state_pub_t = now_mono
        alt_m = float(-self.pos_world[2])
        payload = {
            'phase': self.phase,
            'mode': self.s6_mode,
            'target_alt_m': round(self.target_alt_m, 3),
            'alt_m': round(alt_m, 4),
            'vz_ned': round(float(self.vel[2]), 4),
            'imu_az': round(self._imu_az, 3),
            'imu_az_dev': round(self._imu_az_dev, 3),
            'contact_latched': self._contact_latched,
            'contact_count': self._contact_count,
            'm_hat_prior': round(self.m_hat_prior, 3),
            'az_ff_ned': round(float(az_ff_ned), 4),
        }
        self.pub_state.publish(String(data=json.dumps(payload, separators=(',', ':'))))

    def _detect_contact(self, now_mono: float) -> bool:
        if self._ext_contact_req:
            self._ext_contact_req = False
            return True
        if now_mono - self._contact_t < self.contact_cooldown_s:
            return False
        imu_fresh = (now_mono - self._imu_t) <= 0.15
        imu_hit = imu_fresh and (self._imu_az_dev >= self.contact_imu_thresh)
        vz_hit = float(self.vel[2]) >= self.contact_vz_thresh
        return bool(imu_hit or vz_hit)

    def control(self):
        now = time.monotonic()
        if not self._lpos_valid:
            return

        # 记录原地起飞点（仅在起飞前锁定一次）
        if self._home_xy is None:
            self._home_xy = self.pos_world[:2].copy()
            self._home_yaw = float(self.yaw)
            self._flight_t0 = now
            self.phase = 'TAKEOFF'
            self.get_logger().warn(
                f'B(S6): 锁定原地起飞点 xy=({self._home_xy[0]:.3f}, {self._home_xy[1]:.3f}) '
                f'yaw={math.degrees(self._home_yaw):.1f}° → 爬升目标高度 {self.target_alt_m:.2f}m'
            )

        # QGC 地面站断连保护（一旦 PX4 报告 gcs_connection_lost=True 立即停止任务并平稳降落）
        if self.land_on_gcs_loss and self.gcs_connection_lost and self.phase != 'LAND':
            self.get_logger().error('B(S6): ⚠️ 检测到 QGC 地面站断开连接 (gcs_connection_lost=True) → 立即停止任务并自动平稳降落！')
            self.phase = 'LAND'
            self.land()
            self._publish_s6_state(now, 0.0)
            return

        # 最长飞行时间兜底
        if self._flight_t0 is not None and (now - self._flight_t0) >= self.max_flight_s:
            self.get_logger().warn(f'B(S6): 达到最大飞行时长 {self.max_flight_s:.0f}s → 自动平稳降落')
            self.phase = 'LAND'
            self.land()
            self._publish_s6_state(now, 0.0)
            return

        alt_m = float(-self.pos_world[2])
        az_ff_ned = 0.0

        # ── 1) TAKEOFF：原地垂直缓慢爬升至 target_alt_m ──
        if self.phase == 'TAKEOFF':
            v = self.hover_velocity(
                self._home_xy,
                self.target_alt_m,
                kp_xy=self.kp_xy,
                max_speed=self.max_xy_speed,
                kp_z=self.kp_z,
                max_climb=self.max_climb_speed,
            )
            self.publish_velocity(v, yaw=self._home_yaw)
            if abs(alt_m - self.target_alt_m) <= self.hover_tol_m and abs(float(self.vel[2])) <= 0.25:
                if self._hover_since is None:
                    self._hover_since = now
                elif (now - self._hover_since) >= self.hover_settle_s:
                    self.phase = 'HOVER_READY'
                    self.get_logger().warn(
                        f'B(S6): ✅ HOVER_READY @ z={alt_m:.2f}m (mode={self.s6_mode}) — 现在可以从侧方抛载荷！'
                    )
            else:
                self._hover_since = None
            self._publish_s6_state(now, 0.0)
            return

        # ── 2) 检查是否到了 /s6/dive 倒计时触发时刻 ──
        if self._dive_trigger_at is not None and now >= self._dive_trigger_at:
            self._dive_trigger_at = None
            self._dive_started_at = now
            self._dive_start_alt_m = alt_m
            self.phase = 'DIVE'
            self.get_logger().warn(f'B(S6): 开始温和下潜 @ z={alt_m:.2f}m (a_dive={self.a_dive:.2f} m/s²)')

        # ── 3) DIVE：温和下潜（受绝对高度底线保护）──
        if self.phase == 'DIVE':
            dt_dive = now - (self._dive_started_at or now)
            hit = self._detect_contact(now)
            if hit:
                self._contact_t = now
                self._contact_count += 1
                self._contact_latched = True
                self.pub_contact.publish(Bool(data=True))
                self.phase = 'CAUGHT_HOLD' if self.s6_mode == 'proposed' else 'HOVER_READY'
                self.get_logger().warn(
                    f'B(S6): 🎯 下潜中检测到触网 #{self._contact_count} '
                    f'(alt={alt_m:.2f}m, imu_dev={self._imu_az_dev:.2f}, vz={self.vel[2]:.2f})'
                )
            elif dt_dive >= self.dive_duration_s or alt_m <= self.dive_min_alt_m:
                self.phase = 'HOVER_READY'
                self.get_logger().warn(f'B(S6): 温和下潜结束 @ z={alt_m:.2f}m → 恢复悬停 {self.target_alt_m:.2f}m')
            else:
                # 水平锁定原点，垂向执行温和下潜 vz_ned = +a_dive * dt（限幅且不破底线）
                v_xy = self.hover_velocity(
                    self._home_xy,
                    alt_m,
                    kp_xy=self.kp_xy,
                    max_speed=self.max_xy_speed,
                    kp_z=0.0,
                    max_climb=0.0,
                )[:2]
                vz_dive = min(0.85, self.a_dive * dt_dive)
                self.publish_velocity(
                    [float(v_xy[0]), float(v_xy[1]), float(vz_dive)],
                    yaw=self._home_yaw,
                    acc_ff=[0.0, 0.0, float(self.a_dive)],
                )
                self._publish_s6_state(now, float(self.a_dive))
                return

        # ── 4) HOVER_READY / CAUGHT_HOLD：悬停接载与触网响应 ──
        if self._detect_contact(now):
            self._contact_t = now
            self._contact_count += 1
            self.pub_contact.publish(Bool(data=True))
            if self.s6_mode == 'proposed':
                self._contact_latched = True
                self.phase = 'CAUGHT_HOLD'
                self.get_logger().warn(
                    f'B(S6): 🎯 触网 #{self._contact_count} → 激活软接导纳 + +m̂g 前馈 '
                    f'(alt={alt_m:.2f}m, imu_dev={self._imu_az_dev:.2f}, vz={self.vel[2]:.2f})'
                )
            else:
                self.get_logger().warn(
                    f'B(S6): 📌 触网 #{self._contact_count} (noff 基线，不加前馈) '
                    f'(alt={alt_m:.2f}m, imu_dev={self._imu_az_dev:.2f}, vz={self.vel[2]:.2f})'
                )
        else:
            self.pub_contact.publish(Bool(data=False))

        # 水平保持在原地起飞点
        v_base = self.hover_velocity(
            self._home_xy,
            self.target_alt_m,
            kp_xy=self.kp_xy,
            max_speed=self.max_xy_speed,
            kp_z=self.kp_z,
            max_climb=self.max_climb_speed,
        )

        if self.s6_mode == 'proposed' and self._contact_latched:
            # 论文 C4：先验质量整定软接导纳 + +m̂g 推力前馈（NED 向上为负）
            z_target_ned = -self.target_alt_m
            z_err_ned = z_target_ned - float(self.pos_world[2])
            vz_adm, az_ff_ned = compute_admittance_vz(
                z_err_ned=z_err_ned,
                vz_ned=float(self.vel[2]),
                m_hat=self.m_hat_prior,
                m0_kg=self.m0_kg,
                max_vz=0.80,
            )
            self.publish_velocity(
                [float(v_base[0]), float(v_base[1]), float(vz_adm)],
                yaw=self._home_yaw,
                acc_ff=[0.0, 0.0, float(az_ff_ned)],
            )
        else:
            self.publish_velocity(v_base, yaw=self._home_yaw, acc_ff=None)

        if now - self._last_log_t >= 3.0:
            self._last_log_t = now
            self.get_logger().info(
                f'B(S6)[{self.phase}/{self.s6_mode}]: alt={alt_m:.2f}m '
                f'xy=({self.pos_world[0]:.2f},{self.pos_world[1]:.2f}) '
                f'latched={self._contact_latched} hits={self._contact_count} az_ff={az_ff_ned:.2f}'
            )
        self._publish_s6_state(now, az_ff_ned)

    step = control


def main():
    rclpy.init()
    node = S6SoloBNode()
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
