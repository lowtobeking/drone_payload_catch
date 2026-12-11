#!/usr/bin/env python3
"""s7_auto_seq.py —— Stage 5 · S7 单机 A 全自动悬停/平飞投掷状态机监视器。

配合 `tools/run_s7_auto_trial.sh` 与 `tools/run_s7_trial.sh` 在 A 机（Jetson）上运行：
  1. 严格保留遥控器人工解锁与切 Offboard 流程（绝不自动解锁，切出 Offboard 立即停止自动指令）；
  2. 进入 HOVER_READY 且 alt >= 0.45 m 连续稳悬 hover_wait_s（默认 3.0 s）后：
       - hover 模式：自动发布 /s7/release（走 release_guard -> payload_servo Pin33 门禁）；
       - cruise 模式：先发布 /s7/cruise_start，加速 cruise_rel_delay_s 后再发布 /s7/release；
  3. 检测到脱扣并等待 post_rel_wait_s（默认 3.0 s）后自动发布 /s7/land 原地平稳降落；
  4. 检测到落地自动上锁并等待 2.0 s 落盘缓冲后干净退出，由外层脚本收包并自动解包分析。
"""
from __future__ import annotations

import argparse
import json
import time

import rclpy
from px4_msgs.msg import VehicleStatus
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String


class S7AutoSeq(Node):
    def __init__(
        self,
        pattern: str = 'hover',
        hover_wait_s: float = 3.0,
        cruise_rel_delay_s: float = 1.0,
        post_rel_wait_s: float = 3.0,
    ):
        super().__init__('s7_auto_seq')
        self.pattern = pattern
        self.hover_wait_s = float(hover_wait_s)
        self.cruise_rel_delay_s = float(cruise_rel_delay_s)
        self.post_rel_wait_s = float(post_rel_wait_s)

        self.arming_state = 1
        self.nav_state = 0
        self.was_in_air = False
        self.hover_ready_since = None
        self.cruise_sent = False
        self.cruise_sent_at = None
        self.release_sent = False
        self.released_since = None
        self.land_sent = False
        self.manual_takeover = False
        self.done = False
        self.disarm_since = None
        self.last_state = {}

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v1', self._cb_status, qos)
        self.create_subscription(String, '/drone_a/s7_state', self._cb_state, 10)
        self.pub_cruise = self.create_publisher(Bool, '/s7/cruise_start', 10)
        self.pub_rel = self.create_publisher(Bool, '/s7/release', 10)
        self.pub_land = self.create_publisher(Bool, '/s7/land', 10)
        self.create_timer(0.1, self._tick)
        print(
            f'[AUTO_SEQ] 就绪 (pattern={self.pattern}, hover={self.hover_wait_s:.1f}s, '
            f'post_rel={self.post_rel_wait_s:.1f}s)：等待遥控器解锁切 Offboard 起飞...',
            flush=True,
        )

    def _cb_status(self, msg):
        self.arming_state = int(msg.arming_state)
        self.nav_state = int(msg.nav_state)

    def _cb_state(self, msg):
        try:
            self.last_state = json.loads(msg.data)
        except Exception:
            pass

    def _tick(self):
        if self.done:
            return
        now = time.monotonic()
        st = self.last_state
        phase = st.get('phase', '')
        alt = float(st.get('alt_m', 0.0) or 0.0)
        released = bool(st.get('released', False))
        armed = (self.arming_state == 2)
        offboard = (self.nav_state == 14)

        if armed and alt > 0.25:
            self.was_in_air = True

        # 落地并上锁 2 s 后干净退出，触发外层收包与自动解包
        if self.was_in_air and not armed:
            if self.disarm_since is None:
                self.disarm_since = now
                print('[AUTO_SEQ] 检测到安全落地并上锁，2 秒后自动结束录制并解包...', flush=True)
            elif now - self.disarm_since >= 2.0:
                self.done = True
                print('[AUTO_SEQ] DONE', flush=True)
                rclpy.shutdown()
            return
        else:
            self.disarm_since = None

        # 人工切出 Offboard 立即放弃自动发令
        if self.was_in_air and not offboard and not self.land_sent:
            if not self.manual_takeover:
                self.manual_takeover = True
                print(
                    f'[AUTO_SEQ] 检测到人工切出 Offboard (nav_state={self.nav_state})，已停止自动指令',
                    flush=True,
                )
            return

        if not (armed and offboard):
            self.hover_ready_since = None
            return

        # 1) 稳悬就绪后触发 release（或 cruise -> release）
        if not self.release_sent:
            if self.pattern == 'cruise' and self.cruise_sent:
                if now - (self.cruise_sent_at or now) >= self.cruise_rel_delay_s:
                    self.pub_rel.publish(Bool(data=True))
                    self.release_sent = True
                    print(
                        f'[AUTO_SEQ] 平飞段已发送 /s7/release (alt={alt:.2f}m, '
                        f'vx={st.get("vx_ned")}m/s, m_hat={st.get("m_hat_kg")}kg)',
                        flush=True,
                    )
                return

            if phase == 'HOVER_READY' and alt >= 0.45:
                if self.hover_ready_since is None:
                    self.hover_ready_since = now
                    print(
                        f'[AUTO_SEQ] 进入稳悬 (alt={alt:.2f}m, P={st.get("batt_power_w")}W)，'
                        f'稳悬 {self.hover_wait_s:.1f}s 后自动执行下一步...',
                        flush=True,
                    )
                elif now - self.hover_ready_since >= self.hover_wait_s:
                    if self.pattern == 'cruise':
                        self.pub_cruise.publish(Bool(data=True))
                        self.cruise_sent = True
                        self.cruise_sent_at = now
                        print(
                            f'[AUTO_SEQ] 已发送 /s7/cruise_start，{self.cruise_rel_delay_s:.1f}s 后自动开爪...',
                            flush=True,
                        )
                    else:
                        self.pub_rel.publish(Bool(data=True))
                        self.release_sent = True
                        print(
                            f'[AUTO_SEQ] 已发送 /s7/release (alt={alt:.2f}m, '
                            f'P={st.get("batt_power_w")}W, m_hat={st.get("m_hat_kg")}kg)',
                            flush=True,
                        )
            else:
                self.hover_ready_since = None
            return

        # 2) 脱扣后观察 post_rel_wait_s 再自动发 /s7/land
        if not self.land_sent:
            if released and phase in ('POST_RELEASE_HOLD', 'ESCAPE', 'CRUISE'):
                if self.released_since is None:
                    self.released_since = now
                    print(
                        f'[AUTO_SEQ] 检测到脱扣 (phase={phase}, alt={alt:.2f}m)，'
                        f'{self.post_rel_wait_s:.1f}s 后自动降落...',
                        flush=True,
                    )
                elif now - self.released_since >= self.post_rel_wait_s:
                    self.pub_land.publish(Bool(data=True))
                    self.land_sent = True
                    print(f'[AUTO_SEQ] 已发送 /s7/land (alt={alt:.2f}m)', flush=True)


def main():
    parser = argparse.ArgumentParser(description='S7 automated hover/cruise drop sequence watcher')
    parser.add_argument('--pattern', choices=['hover', 'cruise'], default='hover')
    parser.add_argument('--hover-wait-s', type=float, default=3.0)
    parser.add_argument('--cruise-rel-delay-s', type=float, default=1.0)
    parser.add_argument('--post-rel-wait-s', type=float, default=3.0)
    args = parser.parse_args()

    rclpy.init()
    node = S7AutoSeq(
        pattern=args.pattern,
        hover_wait_s=args.hover_wait_s,
        cruise_rel_delay_s=args.cruise_rel_delay_s,
        post_rel_wait_s=args.post_rel_wait_s,
    )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
