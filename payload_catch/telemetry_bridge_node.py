#!/usr/bin/env python3
"""telemetry_bridge_node.py —— 44 字节数传点对点双向协同桥接节点（ROS 2）。

对应 docs/PAPER_SPEC.md §2.2 & §2.3：
- 实机模式（`transport=serial`）：通过 USB-TTL 串口（115200 bps）全双工收发 44 B 定长二进制帧，
  作为 A/B 机间唯一物理协同通道（与 5 GHz Wi-Fi 私有动捕自定位彻底隔离）。
- 仿真/回环模式（`transport=udp`）：本机 UDP 收发，并挂载 `DelayDropFIFO` 软件延迟/丢包注入器，
  支持实验二阶梯延迟（0.08/0.15/0.20/0.25 s）与 15%–20% 丢包压力测试。
- 关键事件帧（A→B: `COMMIT`/`RELEASED`/`ABORT`；B→A: `MSG_B_EVENT`）自动执行 K=5 突发连发与 `seq_id` 幂等去重。
- 串口拆包复用 `extract_frames`（CRC 校验滑动寻帧，伪帧头 0xAA55 不丢后续真帧）；
  时钟统一使用 ROS `get_clock().now()`（真机对齐 Chrony wall clock，仿真自动兼容 `use_sim_time`）。
"""
from __future__ import annotations

import json
import socket
from typing import Optional

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float64MultiArray, String

from .telemetry_codec import (
    FRAME_SIZE,
    MSG_ABORT,
    MSG_B_EVENT,
    MSG_B_STATUS,
    MSG_COMMIT,
    MSG_INTENT,
    MSG_RELEASED,
    MSG_STATE,
    BurstRedundancySender,
    DelayDropFIFO,
    IdempotentReceiver,
    TelemetryPacket,
    encode_packet,
    extract_frames,
    pack_b_status,
    unpack_b_status,
)


class TelemetryBridgeNode(Node):
    """A/B 双机点对点 44 B 数传全双工收发桥。"""

    def __init__(self):
        super().__init__('telemetry_bridge')
        self.declare_parameter('role', 'a')                   # 'a' | 'b'
        self.declare_parameter('transport', 'udp')            # 'udp' | 'serial'
        self.declare_parameter('serial_port', '/dev/ttyUSB0')
        self.declare_parameter('serial_baud', 115200)
        self.declare_parameter('local_host', '127.0.0.1')
        self.declare_parameter('local_port', 14601)
        self.declare_parameter('peer_host', '127.0.0.1')
        self.declare_parameter('peer_port', 14602)
        self.declare_parameter('k_burst', 5)
        self.declare_parameter('burst_dt_s', 0.03)
        self.declare_parameter('inject_delay_s', 0.0)
        self.declare_parameter('inject_jitter_s', 0.0)
        self.declare_parameter('inject_drop_prob', 0.0)
        self.declare_parameter('max_age_s', 1.0)
        self.declare_parameter('formation_topic', '/formation/start')
        self.declare_parameter('formation_abort_topic', '/formation/abort')

        self.role = str(self.get_parameter('role').value).lower()
        if self.role not in ('a', 'b'):
            raise ValueError(f'invalid telemetry_bridge role: {self.role}')
        self.transport = str(self.get_parameter('transport').value).lower()
        self.formation_topic = str(self.get_parameter('formation_topic').value)
        self.formation_abort_topic = str(self.get_parameter('formation_abort_topic').value)

        self.tx = BurstRedundancySender(
            k_burst=int(self.get_parameter('k_burst').value),
            burst_dt_s=float(self.get_parameter('burst_dt_s').value),
        )
        self.rx = IdempotentReceiver(max_age_s=float(self.get_parameter('max_age_s').value))
        self.fifo = DelayDropFIFO(
            delay_s=float(self.get_parameter('inject_delay_s').value),
            jitter_s=float(self.get_parameter('inject_jitter_s').value),
            drop_prob=float(self.get_parameter('inject_drop_prob').value),
        )

        self._sock: Optional[socket.socket] = None
        self._peer_addr = (
            str(self.get_parameter('peer_host').value),
            int(self.get_parameter('peer_port').value),
        )
        self._ser = None
        self._rx_buf = bytearray()
        self._open_link()

        self._latest_m_hat = 0.20
        self._latest_pos = (0.0, 0.0, 0.0)
        self._latest_vel = (0.0, 0.0, 0.0)
        self._b_flags = {'formation_start': False, 'formation_abort': False, 'caught': False}

        if self.role == 'a':
            # A→B 发送：本机状态/意图/释放事件 → 打包 44 B 发数传
            self.create_subscription(Float64MultiArray, '/drone_a/state', self._on_a_state_tx, 10)
            self.create_subscription(Float64MultiArray, '/drone_a/intent', self._on_a_intent_tx, 10)
            self.create_subscription(Float64MultiArray, '/drone_a/release_cmd', self._on_a_cmd_tx, 10)
            self.create_subscription(Bool, '/payload/released', self._on_a_released_tx, 10)
            self.create_subscription(Bool, '/payload/release_abort', self._on_a_abort_tx, 10)
            # B→A 接收：数传解包 → 喂入 A 机本地握手与完成话题
            self.pub_b_ready = self.create_publisher(Float64MultiArray, '/drone_b/ready', 10)
            self.pub_formation_start = self.create_publisher(Bool, self.formation_topic, 10)
            self.pub_formation_abort = self.create_publisher(Bool, self.formation_abort_topic, 10)
            self.pub_caught = self.create_publisher(Bool, '/payload/caught', 10)
        else:
            # A→B 接收：数传解包 → 喂入 B 机本地协同话题（与 Wi-Fi 动捕物理隔离）
            self.pub_a_state = self.create_publisher(Float64MultiArray, '/drone_a/state', 10)
            self.pub_a_intent = self.create_publisher(Float64MultiArray, '/drone_a/intent', 10)
            self.pub_a_cmd = self.create_publisher(Float64MultiArray, '/drone_a/release_cmd', 10)
            self.pub_released = self.create_publisher(Bool, '/payload/released', 10)
            self.pub_release_abort = self.create_publisher(Bool, '/payload/release_abort', 10)
            self.pub_release_init = self.create_publisher(Float64MultiArray, '/payload/release_initial_state', 10)
            # B→A 发送：B 机就绪、编队起止与捕获事件 → 打包 44 B 回传 A 机
            self.create_subscription(Float64MultiArray, '/drone_b/ready', self._on_b_ready_tx, 10)
            self.create_subscription(Bool, self.formation_topic, self._on_b_formation_start_tx, 10)
            self.create_subscription(Bool, self.formation_abort_topic, self._on_b_formation_abort_tx, 10)
            self.create_subscription(Bool, '/payload/caught', self._on_b_caught_tx, 10)

        self.pub_stats = self.create_publisher(String, f'/telemetry_bridge/{self.role}/stats', 10)
        self.create_timer(0.01, self._tick)   # 100 Hz 轮询串口/UDP 与突发重发队列

    def _open_link(self) -> None:
        if self.transport == 'serial':
            import serial  # type: ignore[import-not-found]
            port = str(self.get_parameter('serial_port').value)
            baud = int(self.get_parameter('serial_baud').value)
            self._ser = serial.Serial(port, baudrate=baud, timeout=0.0)
            self.get_logger().info(f'telemetry_bridge({self.role}): serial {port}@{baud}')
        else:
            self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self._sock.setblocking(False)
            self._sock.bind((
                str(self.get_parameter('local_host').value),
                int(self.get_parameter('local_port').value),
            ))
            self.get_logger().info(
                f'telemetry_bridge({self.role}): UDP bind:{self.get_parameter("local_port").value} '
                f'→ {self._peer_addr}'
            )

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _send_raw(self, raw: bytes) -> None:
        if self._ser is not None:
            self._ser.write(raw)
        elif self._sock is not None:
            try:
                self._sock.sendto(raw, self._peer_addr)
            except OSError:
                pass

    # ── A → B TX ──

    def _on_a_state_tx(self, msg: Float64MultiArray) -> None:
        if len(msg.data) < 7:
            return
        self._latest_pos = (float(msg.data[1]), float(msg.data[2]), float(msg.data[3]))
        self._latest_vel = (float(msg.data[4]), float(msg.data[5]), float(msg.data[6]))
        if len(msg.data) >= 8:
            self._latest_m_hat = float(msg.data[7])
        pkt = TelemetryPacket(
            seq_id=self.tx.next_seq(), msg_type=MSG_STATE, phase_code=1,
            t_send=self._now(), pos_ned=self._latest_pos, vel_ned=self._latest_vel,
            m_hat_kg=self._latest_m_hat, t_rel_offset_s=0.0,
        )
        self._send_raw(encode_packet(pkt))

    def _on_a_intent_tx(self, msg: Float64MultiArray) -> None:
        if len(msg.data) < 8:
            return
        m_hat = float(msg.data[8]) if len(msg.data) >= 9 else self._latest_m_hat
        self._latest_m_hat = m_hat
        # p_A 槽位携带消偏意图落点 (ix+dx, iy+dy, z_A)
        pkt = TelemetryPacket(
            seq_id=self.tx.next_seq(), msg_type=MSG_INTENT, phase_code=2,
            t_send=self._now(),
            pos_ned=(float(msg.data[6]), float(msg.data[7]), -float(msg.data[3])),
            vel_ned=(float(msg.data[4]), float(msg.data[5]), 0.0),
            m_hat_kg=m_hat, t_rel_offset_s=0.0,
        )
        self._send_raw(encode_packet(pkt))

    def _on_a_cmd_tx(self, msg: Float64MultiArray) -> None:
        if len(msg.data) < 3:
            return
        action, planned, stamp = float(msg.data[0]), float(msg.data[1]), float(msg.data[2])
        now = self._now()
        if action >= 0.5:
            raw = self.tx.trigger_event(
                now, MSG_COMMIT, 3, self._latest_pos, self._latest_vel,
                self._latest_m_hat, max(0.0, planned - stamp),
            )
            self._send_raw(raw)
        elif action <= -0.5:
            raw = self.tx.trigger_event(
                now, MSG_ABORT, 7, self._latest_pos, self._latest_vel, self._latest_m_hat, 0.0,
            )
            self._send_raw(raw)

    def _on_a_released_tx(self, msg: Bool) -> None:
        if not msg.data:
            return
        raw = self.tx.trigger_event(
            self._now(), MSG_RELEASED, 4, self._latest_pos, self._latest_vel, self._latest_m_hat, 0.0,
        )
        self._send_raw(raw)

    def _on_a_abort_tx(self, msg: Bool) -> None:
        if not msg.data:
            return
        raw = self.tx.trigger_event(
            self._now(), MSG_ABORT, 7, self._latest_pos, self._latest_vel, self._latest_m_hat, 0.0,
        )
        self._send_raw(raw)

    # ── B → A TX ──

    def _on_b_ready_tx(self, msg: Float64MultiArray) -> None:
        if len(msg.data) < 7:
            return
        pkt = pack_b_status(
            seq_id=self.tx.next_seq(),
            t_send=float(msg.data[3]),
            ready=float(msg.data[0]) >= 0.5,
            rel_xy=float(msg.data[1]),
            spd_xy=float(msg.data[2]),
            sigma_abs=float(msg.data[4]),
            sigma_rel=float(msg.data[5]),
            feasible=float(msg.data[6]) >= 0.5,
            formation_start=self._b_flags['formation_start'],
            formation_abort=self._b_flags['formation_abort'],
            caught=self._b_flags['caught'],
            msg_type=MSG_B_STATUS,
        )
        self._send_raw(encode_packet(pkt))

    def _trigger_b_event(self) -> None:
        pkt = pack_b_status(
            seq_id=0,
            t_send=self._now(),
            formation_start=self._b_flags['formation_start'],
            formation_abort=self._b_flags['formation_abort'],
            caught=self._b_flags['caught'],
            msg_type=MSG_B_EVENT,
        )
        raw = self.tx.trigger_event(
            pkt.t_send, MSG_B_EVENT, pkt.phase_code, pkt.pos_ned, pkt.vel_ned, 0.0, 0.0,
        )
        self._send_raw(raw)

    def _on_b_formation_start_tx(self, msg: Bool) -> None:
        if msg.data and not self._b_flags['formation_start']:
            self._b_flags['formation_start'] = True
            self._trigger_b_event()

    def _on_b_formation_abort_tx(self, msg: Bool) -> None:
        if msg.data and not self._b_flags['formation_abort']:
            self._b_flags['formation_abort'] = True
            self._trigger_b_event()

    def _on_b_caught_tx(self, msg: Bool) -> None:
        if msg.data and not self._b_flags['caught']:
            self._b_flags['caught'] = True
            self._trigger_b_event()

    # ── RX & Dispatch ──

    def _read_incoming(self, now: float) -> None:
        if self._ser is not None:
            chunk = self._ser.read(512)
            if chunk:
                self._rx_buf.extend(chunk)
            for frame in extract_frames(self._rx_buf):
                self.fifo.push(frame, now)
        elif self._sock is not None:
            while True:
                try:
                    data, _ = self._sock.recvfrom(256)
                except BlockingIOError:
                    break
                except OSError:
                    break
                if len(data) == FRAME_SIZE:
                    self.fifo.push(data, now)

    def _dispatch_a(self, pkt: TelemetryPacket, age: float, is_new_event: bool) -> None:
        if pkt.msg_type not in (MSG_B_STATUS, MSG_B_EVENT):
            return
        info = unpack_b_status(pkt)
        if pkt.msg_type == MSG_B_STATUS:
            m = Float64MultiArray()
            m.data = [
                1.0 if info['ready'] else 0.0,
                float(info['rel_xy']),
                float(info['spd_xy']),
                float(info['stamp']),
                float(info['sigma_abs']),
                float(info['sigma_rel']),
                1.0 if info['feasible'] else 0.0,
            ]
            self.pub_b_ready.publish(m)
        if pkt.msg_type == MSG_B_STATUS or is_new_event:
            if info['formation_start']:
                self.pub_formation_start.publish(Bool(data=True))
            if info['formation_abort']:
                self.pub_formation_abort.publish(Bool(data=True))
            if info['caught']:
                self.pub_caught.publish(Bool(data=True))

    def _dispatch_b(self, pkt: TelemetryPacket, age: float, is_new_event: bool) -> None:
        if pkt.msg_type == MSG_STATE:
            m = Float64MultiArray()
            m.data = [pkt.t_send, *pkt.pos_ned, *pkt.vel_ned, pkt.m_hat_kg]
            self.pub_a_state.publish(m)
        elif pkt.msg_type == MSG_INTENT:
            m = Float64MultiArray()
            m.data = [
                pkt.t_send, pkt.pos_ned[0], pkt.pos_ned[1], -pkt.pos_ned[2],
                pkt.vel_ned[0], pkt.vel_ned[1], pkt.pos_ned[0], pkt.pos_ned[1], pkt.m_hat_kg,
            ]
            self.pub_a_intent.publish(m)
        elif pkt.msg_type == MSG_COMMIT and is_new_event:
            m = Float64MultiArray()
            m.data = [1.0, pkt.t_rel_sched, pkt.t_send]
            self.pub_a_cmd.publish(m)
        elif pkt.msg_type == MSG_ABORT and is_new_event:
            m = Float64MultiArray()
            m.data = [-1.0, 0.0, pkt.t_send]
            self.pub_a_cmd.publish(m)
            self.pub_release_abort.publish(Bool(data=True))
        elif pkt.msg_type == MSG_RELEASED and is_new_event:
            init = Float64MultiArray()
            init.data = [pkt.t_send, *pkt.pos_ned, *pkt.vel_ned, pkt.m_hat_kg]
            self.pub_release_init.publish(init)
            self.pub_released.publish(Bool(data=True))

    def _tick(self) -> None:
        now = self._now()
        burst = self.tx.poll_burst(now)
        if burst is not None:
            self._send_raw(burst)
        self._read_incoming(now)
        for raw in self.fifo.pop_ready(now):
            pkt, age, is_new = self.rx.receive(raw, now)
            if pkt is not None:
                if self.role == 'a':
                    self._dispatch_a(pkt, age, is_new)
                else:
                    self._dispatch_b(pkt, age, is_new)
        if int(now * 2) != getattr(self, '_last_stat_halfsec', -1):
            self._last_stat_halfsec = int(now * 2)
            self.pub_stats.publish(String(data=json.dumps({
                'role': self.role, 'rx': self.rx.rx_count,
                'bad_crc': self.rx.bad_crc_count, 'dup_event': self.rx.dup_event_count,
                'dropped': self.fifo.dropped,
            })))

    def destroy_node(self):
        if self._ser is not None:
            self._ser.close()
        if self._sock is not None:
            self._sock.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = TelemetryBridgeNode()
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
