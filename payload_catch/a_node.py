#!/usr/bin/env python3
"""A（投送方）节点：起飞 → 悬停在释放点。

M6 垂直堆叠模式下，A 额外把自身【世界系 NED】位姿广播到 `/drone_a/state`，
供 B 做**相对定位**（mesh/UWB 的仿真替身：B 订阅后加噪声/延迟）。

话题格式 Float64MultiArray:
    [t, N, E, D, vN, vE, vD]   （世界系 NED）
"""
from __future__ import annotations

import numpy as np
import rclpy
from std_msgs.msg import Bool, Float64, Float64MultiArray, String

from .px4_iface import Px4Drone
from .stack_drop import _horiz_drift
from .coord_cert import AeroCalibrationTable, cert_threshold, cert_threshold_physical
from .mass_estimator import RLSMassEstimator, adaptive_vertical_gap, weight_loss_ff_accel_ned
from .telemetry_codec import required_release_lead


class ANode(Px4Drone):
    def __init__(self):
        super().__init__('a_node', default_id=0)
        self.declare_parameter('hover_world', [0.0, 0.0, -2.5])   # 世界系 NED
        self.declare_parameter('publish_state', True)
        self.declare_parameter('auto_land', False)          # 捕获后自动降落
        self.declare_parameter('land_after_catch_s', 6.0)   # 捕获后再悬停多久开始着陆流程
        self.declare_parameter('land_xy', [-4.0, 0.0])      # 世界系 NED 着陆点 x,y（与 B 分开）
        self.declare_parameter('land_xy_tol', 0.25)         # 到达着陆点的水平容差
        # ── M6-moving：编队同速巡航（收到 /formation/start 后以 formation_vel 直线飞行）──
        self.declare_parameter('formation_vel', [0.0, 0.0, 0.0])   # 世界系 NED 水平速度
        self.declare_parameter('formation_topic', '/formation/start')
        self.declare_parameter('formation_abort_topic', '/formation/abort')
        # ── 协同释放握手：'direct'(B 直接决定释放) | 'handshake'(B 报就绪→A 作释放权威) ──
        self.declare_parameter('coord_mode', 'direct')
        self.declare_parameter('release_lead', 0.20)     # A 提前发布释放时刻（补命令延迟）
        self.declare_parameter('commit_hold_s', 0.20)    # 就绪门限需持续多久才提交释放
        self.declare_parameter('ready_timeout', 0.5)     # B 就绪消息的新鲜度上限 (s)
        self.declare_parameter('settle_xy_tol', 0.15)    # A “已就位”水平容差 (m)
        self.declare_parameter('settle_alt_tol', 0.15)   # A “已就位”高度容差 (m)
        self.declare_parameter('settle_vtol', 0.20)      # A “已就位”速度上限 (m/s)
        self.declare_parameter('release_xy_tol', 0.12)   # 释放前独立性门限：B 报的对正误差上限
        self.declare_parameter('release_spd_tol', 0.15)  # 释放前独立性门限：B 报的自身速度上限
        # 释放前落点余量闸：rel_xy + |风漂移| + kσ ≤ eff_r − min_margin
        self.declare_parameter('funnel_eff_radius', 0.25)
        self.declare_parameter('min_release_margin', 0.05)
        self.declare_parameter('release_sigma_k', 1.0)
        self.declare_parameter('release_sigma', 0.03)
        self.declare_parameter('release_sigma_max', 0.15)  # σ 上限（防重噪声把闸门卡死）
        self.declare_parameter('use_b_sigma', True)   # 用 B 上报的在线 σ 做余量闸
        self.declare_parameter('gate_use_relative', False)  # 启发式闸用 B 上报的【相对 σ_rel】（修绝对 σ 过度保守）
        self.declare_parameter('release_gate_mode', 'heuristic')  # heuristic | certificate
        self.declare_parameter('cert_eps', 0.05)        # 证书保证水平（certificate 模式）
        self.declare_parameter('cert_sigma_track', 0.02)  # 释放后跟踪残差 σ (m)
        # ── 意图升级：A 广播【预测落点】= 目标点 + 风漂移，B 直接对齐落点 ──
        self.declare_parameter('wind_est', [0.0, 0.0, 0.0])   # A 的风估计 (NED)；可由 PX4 EKF 提供
        self.declare_parameter('payload_drag_k', 0.0)          # 载荷线性阻力 1/s（与 config 一致）
        self.declare_parameter('payload_fall_t', 0.45)         # 标称下落时间 (s)，用于预测漂移
        self.declare_parameter('use_px4_wind', False)          # 用 PX4 EKF 风估计（/fmu/out/wind）代替 wind_est 参数
        self.declare_parameter('wind_topic', '/fmu/out/wind')
        # ── 安全层：释放后 A 定向清场（离开 B 的空域）──
        self.declare_parameter('clear_offset', [2.0, 0.0, 0.0])  # NED 水平清场偏移（从悬停点）
        self.declare_parameter('clear_enable', True)
        # ── 论文升级（docs/PAPER_SPEC.md §3.1–3.4）：质量辨识、均值消偏、失重前馈与前倾脱离 ──
        self.declare_parameter('m0_kg', 2.0)
        self.declare_parameter('payload_mass_init', 0.20)
        self.declare_parameter('online_mass_id', True)
        self.declare_parameter('hover_throttle_empty', 0.45)
        self.declare_parameter('adaptive_gap_enable', False)
        self.declare_parameter('b_base_alt', 1.80)
        self.declare_parameter('aero_debias_enable', True)
        self.declare_parameter('aero_calib_file', '')
        self.declare_parameter('use_abs_sigma', False)
        self.declare_parameter('sigma_tau_servo', 0.02)
        self.declare_parameter('servo_delay_mean_s', 0.06)
        self.declare_parameter('comm_delay_max_s', 0.20)
        self.declare_parameter('pre_release_level_window_s', 0.20)
        self.declare_parameter('weight_loss_ff_enable', True)
        self.declare_parameter('weight_loss_ff_s', 0.35)
        self.declare_parameter('escape_pitch_forward', True)
        self.declare_parameter('escape_speed_xy', 1.4)
        self.declare_parameter('escape_climb_vz', 0.8)
        self.declare_parameter('escape_duration_s', 1.5)
        self.hover = np.asarray(self.get_parameter('hover_world').value, float).reshape(3)
        self.publish_state = bool(self.get_parameter('publish_state').value)
        self.auto_land = bool(self.get_parameter('auto_land').value)
        self.land_after_catch_s = float(self.get_parameter('land_after_catch_s').value)
        self.land_xy = np.asarray(self.get_parameter('land_xy').value, float).reshape(2)
        self.land_xy_tol = float(self.get_parameter('land_xy_tol').value)
        self.formation_vel = np.asarray(self.get_parameter('formation_vel').value,
                                        float).reshape(3)
        self.formation_vel[2] = 0.0
        self._formation = float(np.linalg.norm(self.formation_vel[:2])) > 1e-6
        self._form_t0 = None
        self._form_p0 = None
        self._caught = False
        self._caught_t = None
        self._aborted = False
        self.coord_mode = str(self.get_parameter('coord_mode').value)
        self.release_lead = float(self.get_parameter('release_lead').value)
        self.commit_hold_s = float(self.get_parameter('commit_hold_s').value)
        self.ready_timeout = float(self.get_parameter('ready_timeout').value)
        self.settle_xy_tol = float(self.get_parameter('settle_xy_tol').value)
        self.settle_alt_tol = float(self.get_parameter('settle_alt_tol').value)
        self.settle_vtol = float(self.get_parameter('settle_vtol').value)
        self._ready = None
        self._ready_t = 0.0
        self._released = False
        self._release_cancelled = False
        self._released_at = None      # 已提交释放的绝对时刻（lead 窗口内复核用）
        self._commit_t0 = None        # 提交窗口起点
        self.release_xy_tol = float(self.get_parameter('release_xy_tol').value)
        self.release_spd_tol = float(self.get_parameter('release_spd_tol').value)
        self.funnel_eff_radius = float(self.get_parameter('funnel_eff_radius').value)
        self.min_release_margin = float(self.get_parameter('min_release_margin').value)
        self.release_sigma_k = float(self.get_parameter('release_sigma_k').value)
        self.release_sigma = float(self.get_parameter('release_sigma').value)
        self.release_sigma_max = float(self.get_parameter('release_sigma_max').value)
        self.use_b_sigma = bool(self.get_parameter('use_b_sigma').value)
        self.gate_use_relative = bool(self.get_parameter('gate_use_relative').value)
        self._b_sigma = None
        self._b_sigma_rel = None
        self.release_gate_mode = str(self.get_parameter('release_gate_mode').value).lower()
        self.cert_eps = float(self.get_parameter('cert_eps').value)
        self.cert_sigma_track = float(self.get_parameter('cert_sigma_track').value)
        self._margin_warned = False
        self.wind_est = np.asarray(self.get_parameter('wind_est').value, float).reshape(3)
        self.payload_drag_k = float(self.get_parameter('payload_drag_k').value)
        self.payload_fall_t = float(self.get_parameter('payload_fall_t').value)
        self.clear_offset = np.asarray(self.get_parameter('clear_offset').value,
                                       float).reshape(3)
        self.clear_enable = bool(self.get_parameter('clear_enable').value)
        self.m0_kg = float(self.get_parameter('m0_kg').value)
        self.online_mass_id = bool(self.get_parameter('online_mass_id').value)
        self.hover_throttle_empty = float(self.get_parameter('hover_throttle_empty').value)
        self.adaptive_gap_enable = bool(self.get_parameter('adaptive_gap_enable').value)
        self.b_base_alt = float(self.get_parameter('b_base_alt').value)
        self.aero_debias_enable = bool(self.get_parameter('aero_debias_enable').value)
        self.use_abs_sigma = bool(self.get_parameter('use_abs_sigma').value)
        self.sigma_tau_servo = float(self.get_parameter('sigma_tau_servo').value)
        self.servo_delay_mean_s = float(self.get_parameter('servo_delay_mean_s').value)
        self.comm_delay_max_s = float(self.get_parameter('comm_delay_max_s').value)
        self.pre_release_level_window_s = float(self.get_parameter('pre_release_level_window_s').value)
        self.weight_loss_ff_enable = bool(self.get_parameter('weight_loss_ff_enable').value)
        self.weight_loss_ff_s = float(self.get_parameter('weight_loss_ff_s').value)
        self.escape_pitch_forward = bool(self.get_parameter('escape_pitch_forward').value)
        self.escape_speed_xy = float(self.get_parameter('escape_speed_xy').value)
        self.escape_climb_vz = float(self.get_parameter('escape_climb_vz').value)
        self.escape_duration_s = float(self.get_parameter('escape_duration_s').value)
        aero_calib_file = str(self.get_parameter('aero_calib_file').value).strip()
        if aero_calib_file:
            self._aero_table = AeroCalibrationTable.from_file(aero_calib_file)
            self.get_logger().info(f'A: 已加载实测下洗流标定表 {aero_calib_file}')
        else:
            self._aero_table = AeroCalibrationTable()
        self._mass_est = RLSMassEstimator(
            m0_kg=self.m0_kg,
            init_m_hat=float(self.get_parameter('payload_mass_init').value),
        )
        self._released_event_t = None
        self._payload_released = False
        self._release_unconfirmed = False
        self.declare_parameter('release_confirmation_mode','sensor')
        self.release_confirmation_mode=self.get_parameter('release_confirmation_mode').value
        self.declare_parameter('expected_release_id','')
        self.declare_parameter('expected_servo_signature','')
        self.expected_release_id=self.get_parameter('expected_release_id').value
        self.expected_servo_signature=self.get_parameter('expected_servo_signature').value
        self.pub_state = self.create_publisher(Float64MultiArray, '/drone_a/state', 10)
        self.pub_intent = self.create_publisher(Float64MultiArray, '/drone_a/intent', 10)
        self.pub_release_cmd = self.create_publisher(Float64MultiArray, '/drone_a/release_cmd', 10)
        self.pub_release_abort = self.create_publisher(Bool, '/payload/release_abort', 10)
        self.pub_release_at = self.create_publisher(Float64, '/payload/release_at', 10)
        self.create_subscription(Bool, '/payload/caught', self._on_caught, 10)
        self.create_subscription(Bool, '/payload/released', self._on_released, 10)
        self.create_subscription(String,'/payload/release_action_complete',self._on_action_complete,10)
        self.pub_pong = self.create_publisher(Float64MultiArray, '/coord/pong', 10)
        self._a_pub_stamp=None
        if self.publish_state:self.create_timer(.05,self._pub_state)
        self.create_subscription(Float64MultiArray, '/coord/ping', self._on_ping, 10)
        self.use_px4_wind = bool(self.get_parameter('use_px4_wind').value)
        if self.use_px4_wind:
            try:
                from px4_msgs.msg import Wind as Px4Wind
                self.create_subscription(Px4Wind, str(self.get_parameter('wind_topic').value),
                                         self._on_px4_wind, 10)
                self.get_logger().warn('A: use_px4_wind=True（用 PX4 EKF 风估计做预测落点）')
            except Exception as e:  # noqa: BLE001
                self.get_logger().warn(f'A: px4_msgs Wind 不可用（忽略）: {e}')
        if self.coord_mode == 'handshake':
            self.create_subscription(Float64MultiArray, '/drone_b/ready', self._on_b_ready, 10)
            self.get_logger().warn('A: coord_mode=handshake（B 报就绪 → A 作释放权威）')
        if self._formation:
            self.create_subscription(Bool, str(self.get_parameter('formation_topic').value),
                                     self._on_formation_start, 10)
            self.create_subscription(Bool, str(self.get_parameter('formation_abort_topic').value),
                                     self._on_abort, 10)
            self.get_logger().warn(f'A: 编队模式 formation_vel={self.formation_vel}')

    def _on_formation_start(self, msg):
        if msg.data and self.mission_allowed() and self._form_t0 is None:
            self._form_t0 = self.get_clock().now().nanoseconds * 1e-9
            self._form_p0 = self.pos_world[:2].copy()
            self.get_logger().warn(
                f'A: /formation/start → 编队巡航 vel={self.formation_vel[:2]} from {self._form_p0.round(2)}')

    def _on_px4_wind(self, msg):
        """PX4 EKF 风估计（NED 水平）→ wind_est，用于意图里的预测落点。"""
        self.wind_est[0] = float(msg.windspeed_north)
        self.wind_est[1] = float(msg.windspeed_east)

    def _on_action_complete(self,msg):
        import json
        try:
            d=json.loads(msg.data);now=self.get_clock().now().nanoseconds*1e-9
            if (self.release_confirmation_mode!='timed' or d.get('confirmation_mode')!='timed'
                    or d.get('mock') is not False or d.get('physically_confirmed') is not False
                    or d.get('detached_at') is not None or d.get('session')!=self._supervisor_session
                    or not isinstance(d.get('nonce'),str) or not d['nonce']
                    or not self._released or self._release_cancelled or self._payload_released
                    or (self.expected_release_id and d.get('release_id')!=self.expected_release_id)
                    or (self.expected_servo_signature and d.get('servo_signature')!=self.expected_servo_signature)):
                return
            stamp,done,edge,planned=d['stamp'],d['action_completed_at'],d['estimated_detach_at'],d['planned_at']
            if (any(type(v) not in (int,float) or not np.isfinite(v) for v in (stamp,done,edge,planned))
                    or not 0<=now-stamp<=.2 or not 0<=stamp-done<=.2
                    or not 0<=done-edge<=.05 or abs(planned-self._released_at)>.02):return
            self._release_unconfirmed=True
            self._on_released(Bool(data=True))
        except (KeyError,ValueError,TypeError):return

    def _on_released(self, msg):
        if (getattr(self,'release_confirmation_mode','sensor')=='timed'
                and not getattr(self,'_release_unconfirmed',False)):return
        if msg.data and not self._payload_released:
            self._payload_released = True
            self._released_event_t = self.get_clock().now().nanoseconds * 1e-9
            m_hat = self._mass_est.m_hat if hasattr(self, '_mass_est') else 0.20
            evidence='定时开锁动作完成，物块脱离未确认' if getattr(self,'_release_unconfirmed',False) else '传感器报告脱离'
            self.get_logger().warn(
                f'A: {evidence} (m̂={m_hat:.3f}kg) → 触发失重前馈与前倾拉升脱离')

    def _on_abort(self, msg):
        """编队释放超时中止：A 停止巡航，保留载荷并进入降落流程。"""
        if msg.data and not self._aborted:
            self._aborted = True
            self._caught_t = self.get_clock().now().nanoseconds * 1e-9
            self.get_logger().error('A: 收到 /formation/abort → 停止巡航，保留载荷并降落')

    def _on_caught(self, msg):
        if msg.data and not self._caught:
            self._caught = True
            self._caught_t = self.get_clock().now().nanoseconds * 1e-9
            self.get_logger().warn('A: 收到 /payload/caught')

    def _on_b_ready(self, msg):
        """B 报就绪：data=[ready(0/1), rel_xy, spd_xy, stamp, (sigma_abs), (sigma_rel)]。"""
        if (len(msg.data)<7 or not np.all(np.isfinite(msg.data))
                or msg.data[0] not in (0.,1.) or msg.data[6] not in (0.,1.)
                or any(msg.data[i]<0 for i in (1,2,4,5))):
            self._ready=None;return
        if self._ready is not None and float(msg.data[3])<=float(self._ready[3]):return
        now=self.get_clock().now().nanoseconds*1e-9
        if not 0 <= now-float(msg.data[3]) <= self.ready_timeout:
            self._ready=None;return
        self._ready = list(msg.data)
        self._ready_t = float(msg.data[3])
        if len(msg.data) >= 5:
            self._b_sigma = float(msg.data[4])
        if len(msg.data) >= 6:
            self._b_sigma_rel = float(msg.data[5])

    def _on_ping(self, msg):
        """时钟同步：回显 B 的发送时刻 + A 的接收时刻。"""
        if len(msg.data)!=1 or not np.all(np.isfinite(msg.data)):return
        now = self.get_clock().now().nanoseconds * 1e-9
        r = Float64MultiArray()
        r.data = [float(msg.data[0]), float(now)]
        self.pub_pong.publish(r)

    def _coord_tick(self, now):
        """广播意图（悬停目标 / 编队移动参考点）；handshake 时作释放权威发释放时刻 + ack。"""
        if self._release_cancelled:
            self.publish_release_permit(False);return
        if not self.mission_allowed():
            self.publish_release_permit(False)
            if self._released and self._released_at is not None and now<self._released_at:
                self._abort_release(now,'safety / operator / Offboard interlock')
            self._commit_t0=None;return
        in_formation = self._formation and self._form_t0 is not None
        if in_formation:
            ref_xy = self._form_p0 + self.formation_vel[:2] * (now - self._form_t0)
            ix, iy = float(ref_xy[0]), float(ref_xy[1])
        else:
            ix, iy = float(self.hover[0]), float(self.hover[1])
        # 预测落点 = 目标点 + 风漂移 + 下洗流确定性均值消偏 μ_aero(m_hat, v_A)
        m_hat = self._mass_est.m_hat if hasattr(self, '_mass_est') else 0.20
        v_xy_ref = self.formation_vel[:2] if in_formation else getattr(self, 'vel', np.zeros(3))[:2]
        dx = _horiz_drift(float(self.wind_est[0]), 'linear', self.payload_drag_k, self.payload_fall_t)
        dy = _horiz_drift(float(self.wind_est[1]), 'linear', self.payload_drag_k, self.payload_fall_t)
        aero_en = bool(getattr(self, 'aero_debias_enable', False)) and hasattr(self, '_aero_table')
        mu_aero = self._aero_table.mean_drift_xy(m_hat, v_xy_ref) if aero_en else np.zeros(2)
        m = Float64MultiArray()
        m.data = [now, ix, iy, float(-self.hover[2]),
                  float(self.formation_vel[0]), float(self.formation_vel[1]),
                  ix + dx + float(mu_aero[0]), iy + dy + float(mu_aero[1]),
                  float(m_hat)]
        self.pub_intent.publish(m)
        if self.coord_mode != 'handshake':
            return
        # A 自身就位（独立于 B 的 ready；提交窗口与 lead 窗口复核都用它）
        if in_formation:
            settled = float(np.linalg.norm(self.vel[:2] - self.formation_vel[:2])) < self.settle_vtol
        else:
            settled = (float(np.linalg.norm(self.pos_world[:2] - self.hover[:2])) < self.settle_xy_tol
                       and abs(-self.pos_world[2] - (-self.hover[2])) < self.settle_alt_tol
                       and float(np.linalg.norm(self.vel)) < self.settle_vtol)
        # ── 释放门限评估（提交窗口用）──
        drift_mag = float(np.hypot(dx, dy))
        gate_ok = True
        reason = ''
        sigma = self.release_sigma
        if self._ready is None or (now - self._ready_t) > self.ready_timeout:
            gate_ok, reason = False, 'ready 不新鲜'
        elif float(self._ready[0]) < 0.5:
            gate_ok, reason = False, 'B 未就绪'
        elif len(self._ready)<7 or float(self._ready[6])<.5:
            gate_ok,reason=False,'B 捕获／刹车规划不可行'
        elif len(self._ready) >= 3 and (float(self._ready[1]) > self.release_xy_tol
                                        or float(self._ready[2]) > self.release_spd_tol):
            gate_ok, reason = False, 'B 对正质量超门限'
        else:
            sigma = self.release_sigma
            if self.release_gate_mode == 'certificate':
                # 证书闸（论文 §3.1）：两层物理 σ_m(m_hat, v_A) + 精确 Rice 阈值 T(ε)
                s_rel = (self._b_sigma_rel if self._b_sigma_rel is not None
                         else (self._b_sigma if self._b_sigma is not None else self.release_sigma))
                v_a_spd = float(np.linalg.norm(v_xy_ref))
                if aero_en:
                    T, sigma_m = cert_threshold_physical(
                        eps=self.cert_eps,
                        r_eff=self.funnel_eff_radius,
                        margin=self.min_release_margin,
                        mass_kg=m_hat,
                        v_a=v_a_spd,
                        sigma_rel_eff=s_rel,
                        sigma_tau_servo=float(getattr(self, 'sigma_tau_servo', 0.02)),
                        aero_table=self._aero_table,
                        mode='exact',
                        use_abs_sigma=bool(getattr(self, 'use_abs_sigma', False)),
                    )
                else:
                    sigma_m = float(np.sqrt(s_rel ** 2 + self.cert_sigma_track ** 2))
                    T = cert_threshold('exact', self.cert_eps, self.funnel_eff_radius,
                                       self.min_release_margin, sigma_m)
                rel_est = float(self._ready[1]) + drift_mag
                if rel_est > T:
                    gate_ok = False
                    reason = (f'证书闸 rel={rel_est:.3f} > T={T:.3f} '
                              f'(σ_m={sigma_m:.3f}, m̂={m_hat:.2f}kg, ε={self.cert_eps})')
                    if not self._margin_warned:
                        self._margin_warned = True
                        self.get_logger().warn(f'A: {reason}，暂不释放')
                elif not settled:
                    gate_ok, reason = False, 'A 未就位'
                sigma = sigma_m
            else:
                # 启发式闸：默认绝对 σ 较大者；gate_use_relative 时改用**相对 σ_rel**（不叠加绝对 eph）
                if self.gate_use_relative and self._b_sigma_rel is not None:
                    sigma = self._b_sigma_rel
                else:
                    if self.use_b_sigma and self._b_sigma is not None:
                        sigma = max(sigma, self._b_sigma)
                    if self.sensor_constraints_enable and self.sensor_use_ekf_sigma:
                        sigma = max(sigma, self.pos_sigma_h)
                sigma = min(sigma, self.release_sigma_max)
                pred_miss = float(self._ready[1]) + drift_mag + self.release_sigma_k * sigma
                if pred_miss > self.funnel_eff_radius - self.min_release_margin:
                    gate_ok = False
                    reason = f'落点余量不足 {pred_miss:.3f}'
                    if not self._margin_warned:
                        self._margin_warned = True
                        self.get_logger().warn(
                            f'A: 落点余量不足 pred_miss={pred_miss:.3f} > '
                            f'{self.funnel_eff_radius - self.min_release_margin:.3f}，暂不释放')
                elif not settled:
                    gate_ok, reason = False, 'A 未就位'

        self.publish_release_permit(gate_ok)
        # Lead window must recheck BOTH members, not just A settled position.
        if self._released:
            if (self._released_at is not None and now < self._released_at
                    and not gate_ok):
                self._abort_release(now, reason or 'dual-aircraft release interlock')
            return

        if not gate_ok:
            self._commit_t0 = None
            return
        # ── 提交窗口：需持续 gate_ok 达 commit_hold_s，避免单拍抖动误释放 ──
        if self._commit_t0 is None:
            self._commit_t0 = now
            self.get_logger().warn(
                f'A: 就绪门限通过 → 进入释放提交窗口 ({self.commit_hold_s:.2f}s)')
            return
        if (now - self._commit_t0) < self.commit_hold_s:
            return
        # ── 提交：发布释放时刻 + ack ──
        t_rel = now + self.release_lead
        self._released_at = t_rel
        self.pub_release_at.publish(Float64(data=t_rel))
        c = Float64MultiArray()
        c.data = [1.0, t_rel, now]
        self.pub_release_cmd.publish(c)
        self._released = True
        self._commit_t0 = None
        self.get_logger().warn(
            f'A: 释放权威发布 release@{t_rel:.2f}s '
            f'(lead={self.release_lead}, σ={sigma:.3f})')

    def _abort_release(self, now, reason):
        """撤销释放并锁存本轮取消；恢复飞行不允许再次开锁。"""
        self.get_logger().error(f'A: 释放前复核失败 → 取消释放: {reason}')
        self.pub_release_abort.publish(Bool(data=True))
        c = Float64MultiArray()
        c.data = [-1.0, 0.0, now]
        self.pub_release_cmd.publish(c)
        self._released = False
        self._release_cancelled = True
        self._released_at = None
        self._commit_t0 = None

    def on_safety_stop(self,reason):
        self._release_cancelled=True
        self.publish_release_permit(False)
        if getattr(self,'_released',False) and not getattr(self,'_payload_released',False):
            self._abort_release(self.get_clock().now().nanoseconds*1e-9,reason)
        self._ready=None;self._commit_t0=None;self._form_t0=None

    def on_operator_resume(self):
        self._ready=None;self._commit_t0=None;self._form_t0=None

    def control(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        # 进场在线质量辨识 + 质量自适应垂向高度（仅在未脱扣前更新）
        if self.online_mass_id and not self._payload_released and self._pos_ok:
            est_az = float(getattr(self, 'acc', np.zeros(3))[2]) if hasattr(self, 'acc') else 0.0
            roll = float(getattr(self, 'roll', 0.0))
            pitch = float(getattr(self, 'pitch', 0.0))
            thrust_n = (self.m0_kg + self._mass_est.m_hat) * (9.81 - est_az)
            self._mass_est.update(thrust_n, est_az, roll_rad=roll, pitch_rad=pitch)
        if self.adaptive_gap_enable and not self._payload_released:
            gap_z = adaptive_vertical_gap(self._mass_est.m_hat)
            self.hover[2] = -(self.b_base_alt + gap_z)
        self._coord_tick(now)
        if self._tick_count % int(self.hz) == 0:
            self.get_logger().info(
                f'A safe={self._safety_state} pos_w={self.pos_world.round(2)} '
                f'vel={self.vel.round(2)} m_hat={self._mass_est.m_hat:.3f}kg released={self._released}')
        # 捕获后：先飞到自己的着陆点（保持高度），到位后再落地
        if self.auto_land and (self._caught or self._aborted) and not self._landing:
            if now - self._caught_t >= self.land_after_catch_s:
                if float(np.linalg.norm(self.pos_world[:2] - self.land_xy)) < self.land_xy_tol:
                    self.land()
                else:
                    v = self.hover_velocity(self.land_xy, -self.hover[2], kp_xy=1.2,
                                            max_speed=1.5, kp_z=1.2, max_climb=1.0)
                    self.publish_velocity(v, yaw=self.yaw)
                if self.publish_state:
                    self._pub_state()
                return
            # 等待降落期间：原地保持（编队模式下不要飞回原点）
            v = self.hover_velocity(self.pos_world[:2], -self.pos_world[2], kp_xy=1.2,
                                    max_speed=1.0, kp_z=1.2, max_climb=1.0)
            self.publish_velocity(v, yaw=self.yaw)
            if self.publish_state:
                self._pub_state()
            return
        # 脱扣瞬间：失重前馈抑制 (-m_hat*g) + 前倾加速拉升气动解耦脱离（严禁抬头急刹）
        if self._payload_released and self.escape_pitch_forward and self._released_event_t is not None:
            dt_rel = now - self._released_event_t
            if 0.0 <= dt_rel <= self.escape_duration_s:
                if self._formation and float(np.linalg.norm(self.formation_vel[:2])) > 1e-3:
                    fwd = self.formation_vel[:2] / float(np.linalg.norm(self.formation_vel[:2]))
                elif float(np.linalg.norm(self.clear_offset[:2])) > 1e-3:
                    fwd = self.clear_offset[:2] / float(np.linalg.norm(self.clear_offset[:2]))
                else:
                    fwd = np.array([1.0, 0.0])
                v_esc = np.array([
                    float(fwd[0]) * self.escape_speed_xy,
                    float(fwd[1]) * self.escape_speed_xy,
                    -abs(self.escape_climb_vz),   # NED: -z 为向上拉升
                ])
                acc_ff = (weight_loss_ff_accel_ned(self._mass_est.m_hat, self.m0_kg)
                          if (self.weight_loss_ff_enable and dt_rel <= self.weight_loss_ff_s)
                          else None)
                self.publish_velocity(v_esc, yaw=self.yaw, acc_ff=acc_ff)
                if self.publish_state:
                    self._pub_state()
                return
        # 编队同速巡航：沿 formation_vel 方向直线飞行（位置参考 + 速度前馈）
        if self._formation and self._form_t0 is not None:
            # 脱扣前 0.2s 平飞无摆窗口：施加近零水平加速度，消除圆柱摆动与机械爪刮蹭
            in_level_win = (
                self._released and not self._payload_released
                and self._released_at is not None
                and 0.0 <= (self._released_at - now) <= self.pre_release_level_window_s
            )
            if in_level_win:
                v = np.array([float(self.formation_vel[0]), float(self.formation_vel[1]),
                              float(np.clip(-1.2 * (-self.hover[2] - (-self.pos_world[2])), -0.8, 0.8))])
            else:
                t = now - self._form_t0
                ref_xy = self._form_p0 + self.formation_vel[:2] * t
                v = self.hover_velocity(ref_xy, -self.hover[2], kp_xy=1.2,
                                        max_speed=1.5 * max(1.0, float(np.linalg.norm(self.formation_vel[:2])) * 2.0),
                                        kp_z=1.2, max_climb=1.0)
                v[:2] += self.formation_vel[:2]
            self.publish_velocity(v, yaw=self.yaw)
            if self.publish_state:
                self._pub_state()
            return
        # 世界系目标（A 原点在世界 (0,0,0)，world_offset 默认 0）
        # 安全层：释放后向 clear_offset 方向清场，给 B 让出空域
        tgt_xy = self.hover[:2]
        if self.clear_enable and self._payload_released:
            tgt_xy = self.hover[:2] + self.clear_offset[:2]
        v = self.hover_velocity(tgt_xy, -self.hover[2],
                                kp_xy=1.0, max_speed=1.5, kp_z=1.0, max_climb=1.0)
        self.publish_velocity(v, yaw=self.yaw)
        if self.publish_state:
            self._pub_state()

    def _pub_state(self):
        if not self._pos_ok or self._last_pos_t==self._a_pub_stamp:return
        if self.get_clock().now().nanoseconds*1e-9-self._last_pos_t>1.:return
        self._a_pub_stamp=self._last_pos_t
        pw = self.pos_world
        m = Float64MultiArray()
        m.data = [float(self._last_pos_t),
                  float(pw[0]), float(pw[1]), float(pw[2]),
                  float(self.vel[0]), float(self.vel[1]), float(self.vel[2]),
                  float(self._mass_est.m_hat)]
        self.pub_state.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = ANode()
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
