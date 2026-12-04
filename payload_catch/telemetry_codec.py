#!/usr/bin/env python3
"""telemetry_codec.py —— 44 字节定长数传二进制协议、K=5 突发冗余与延迟/丢包 FIFO（零 ROS 依赖）。

对应 docs/PAPER_SPEC.md §2.3 & §3.2：
帧布局（精确 44 字节，大端/小端统一用小端 `<`）：
  [帧头 2B: 0xAA, 0x55]
  [seq_id 2B: uint16]
  [msg_type_phase 1B: high 4-bit msg_type | low 4-bit phase]
  [t_send 8B: float64 (s)]
  [p_A 12B: 3 × float32 (NED m)]
  [v_A 12B: 3 × float32 (NED m/s)]
  [m_hat_g 2B: uint16 (g, 分辨率 1g)]
  [t_rel_ms 3B: uint24 (相对 t_send 的毫秒偏移, 0..16777215 ms)]
  [crc16 2B: uint16 (CRC-16/CCITT-FALSE)]
  总长 = 2 + 2 + 1 + 8 + 12 + 12 + 2 + 3 + 2 = 44 B
"""
from __future__ import annotations

import math
import struct
from collections import deque
from dataclasses import dataclass
from typing import Deque, Dict, List, Optional, Sequence, Tuple

import numpy as np

MAGIC = b'\xAA\x55'
FRAME_SIZE = 44
_BODY_FMT = '<2sHBd3f3fH3s'   # 2+2+1+8+12+12+2+3 = 42 bytes
assert struct.calcsize(_BODY_FMT) + 2 == FRAME_SIZE

MSG_STATE = 0
MSG_INTENT = 1
MSG_COMMIT = 2
MSG_RELEASED = 3
MSG_ABORT = 4
MSG_B_STATUS = 5
MSG_B_EVENT = 6

EVENT_MSG_TYPES = (MSG_COMMIT, MSG_RELEASED, MSG_ABORT, MSG_B_EVENT)

# B→A 状态/事件位掩码（装入 phase_code 低 4 bit）
B_FLAG_READY = 0x01
B_FLAG_FEASIBLE = 0x02
B_FLAG_FORMATION_START = 0x04
B_FLAG_CAUGHT = 0x08


def crc16_ccitt(data: bytes) -> int:
    """CRC-16/CCITT-FALSE (poly=0x1021, init=0xFFFF)。"""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


@dataclass(frozen=True)
class TelemetryPacket:
    """44 字节数传协议逻辑包。"""
    seq_id: int
    msg_type: int
    phase_code: int
    t_send: float
    pos_ned: Tuple[float, float, float]
    vel_ned: Tuple[float, float, float]
    m_hat_kg: float = 0.20
    t_rel_offset_s: float = 0.0

    @property
    def t_rel_sched(self) -> float:
        return self.t_send + self.t_rel_offset_s


def encode_packet(pkt: TelemetryPacket) -> bytes:
    """将 TelemetryPacket 编码为精确 44 字节二进制帧。"""
    seq = int(pkt.seq_id) & 0xFFFF
    tp = ((int(pkt.msg_type) & 0x0F) << 4) | (int(pkt.phase_code) & 0x0F)
    m_g = max(0, min(65535, int(round(float(pkt.m_hat_kg) * 1000.0))))
    rel_ms = max(0, min(0xFFFFFF, int(round(max(0.0, float(pkt.t_rel_offset_s)) * 1000.0))))
    rel_bytes = rel_ms.to_bytes(3, 'little')
    px, py, pz = (float(pkt.pos_ned[0]), float(pkt.pos_ned[1]), float(pkt.pos_ned[2]))
    vx, vy, vz = (float(pkt.vel_ned[0]), float(pkt.vel_ned[1]), float(pkt.vel_ned[2]))
    body = struct.pack(
        _BODY_FMT, MAGIC, seq, tp, float(pkt.t_send),
        px, py, pz, vx, vy, vz, m_g, rel_bytes,
    )
    crc = crc16_ccitt(body)
    return body + struct.pack('<H', crc)


def decode_packet(raw: bytes) -> Optional[TelemetryPacket]:
    """校验帧头与 CRC16 后解码 44 字节帧；损坏帧返回 None。"""
    if len(raw) != FRAME_SIZE or raw[:2] != MAGIC:
        return None
    body = raw[:-2]
    expected_crc = struct.unpack('<H', raw[-2:])[0]
    if crc16_ccitt(body) != expected_crc:
        return None
    _, seq, tp, t_send, px, py, pz, vx, vy, vz, m_g, rel_bytes = struct.unpack(_BODY_FMT, body)
    if not all(math.isfinite(x) for x in (t_send, px, py, pz, vx, vy, vz)):
        return None
    rel_ms = int.from_bytes(rel_bytes, 'little')
    return TelemetryPacket(
        seq_id=seq,
        msg_type=(tp >> 4) & 0x0F,
        phase_code=tp & 0x0F,
        t_send=float(t_send),
        pos_ned=(float(px), float(py), float(pz)),
        vel_ned=(float(vx), float(vy), float(vz)),
        m_hat_kg=float(m_g) / 1000.0,
        t_rel_offset_s=float(rel_ms) / 1000.0,
    )


class BurstRedundancySender:
    """关键事件帧（COMMIT / RELEASED / ABORT）K=5 突发连发调度器。"""

    def __init__(self, k_burst: int = 5, burst_dt_s: float = 0.03):
        self.k_burst = max(1, int(k_burst))
        self.burst_dt_s = max(0.005, float(burst_dt_s))
        self._seq = 0
        self._active_pkt: Optional[TelemetryPacket] = None
        self._remaining = 0
        self._next_tx = 0.0

    @property
    def burst_duration_s(self) -> float:
        return (self.k_burst - 1) * self.burst_dt_s

    def next_seq(self) -> int:
        self._seq = (self._seq + 1) & 0xFFFF
        return self._seq

    def trigger_event(
        self,
        now: float,
        msg_type: int,
        phase_code: int,
        pos_ned: Sequence[float],
        vel_ned: Sequence[float],
        m_hat_kg: float,
        t_rel_offset_s: float = 0.0,
    ) -> bytes:
        """立即产生首帧并排入后续 K-1 帧同 seq_id 突发重发队列。"""
        pkt = TelemetryPacket(
            seq_id=self.next_seq(),
            msg_type=msg_type,
            phase_code=phase_code,
            t_send=float(now),
            pos_ned=(float(pos_ned[0]), float(pos_ned[1]), float(pos_ned[2])),
            vel_ned=(float(vel_ned[0]), float(vel_ned[1]), float(vel_ned[2])),
            m_hat_kg=float(m_hat_kg),
            t_rel_offset_s=float(t_rel_offset_s),
        )
        self._active_pkt = pkt
        self._remaining = self.k_burst - 1
        self._next_tx = float(now) + self.burst_dt_s
        return encode_packet(pkt)

    def poll_burst(self, now: float) -> Optional[bytes]:
        """在主循环周期调用，到达重发间隔时返回下一帧冗余字节串（同 seq_id）。"""
        if self._active_pkt is None or self._remaining <= 0:
            return None
        if float(now) < self._next_tx:
            return None
        self._remaining -= 1
        self._next_tx = float(now) + self.burst_dt_s
        return encode_packet(self._active_pkt)


class IdempotentReceiver:
    """接收端幂等去重与包龄统计器。"""

    def __init__(self, max_age_s: float = 1.0):
        self.max_age_s = float(max_age_s)
        self._seen_events: Dict[int, int] = {}   # msg_type -> last_seq_id
        self.rx_count = 0
        self.bad_crc_count = 0
        self.dup_event_count = 0

    def receive(self, raw: bytes, now: float) -> Tuple[Optional[TelemetryPacket], float, bool]:
        """解析帧并返回 `(pkt, age_s, is_new_event)`。

        对事件帧（COMMIT/RELEASED/ABORT），同一 `(msg_type, seq_id)` 仅首次返回 `is_new_event=True`，
        后续冗余副本返回 `is_new_event=False`（防重复状态跳变）。
        """
        pkt = decode_packet(raw)
        if pkt is None:
            self.bad_crc_count += 1
            return None, math.inf, False
        age = max(0.0, float(now) - pkt.t_send)
        if age > self.max_age_s:
            return None, age, False
        self.rx_count += 1
        is_new_event = False
        if pkt.msg_type in EVENT_MSG_TYPES:
            if self._seen_events.get(pkt.msg_type) != pkt.seq_id:
                self._seen_events[pkt.msg_type] = pkt.seq_id
                is_new_event = True
            else:
                self.dup_event_count += 1
        return pkt, age, is_new_event


class DelayDropFIFO:
    """软件时间戳 FIFO 延迟与随机丢包注入器（用于实验二阶梯延迟与丢包压力测试）。"""

    def __init__(self, delay_s: float = 0.0, jitter_s: float = 0.0, drop_prob: float = 0.0, seed: int = 0):
        self.delay_s = max(0.0, float(delay_s))
        self.jitter_s = max(0.0, float(jitter_s))
        self.drop_prob = max(0.0, min(1.0, float(drop_prob)))
        self._rng = np.random.default_rng(int(seed))
        self._q: Deque[Tuple[float, bytes]] = deque()
        self.dropped = 0

    def push(self, raw: bytes, now: float) -> bool:
        """推入一帧，若被模拟丢包返回 False。"""
        if self.drop_prob > 0.0 and float(self._rng.random()) < self.drop_prob:
            self.dropped += 1
            return False
        j = float(self._rng.uniform(-self.jitter_s, self.jitter_s)) if self.jitter_s > 0.0 else 0.0
        deliver_at = float(now) + max(0.0, self.delay_s + j)
        self._q.append((deliver_at, raw))
        return True

    def pop_ready(self, now: float) -> List[bytes]:
        """取出所有到达投递时刻的帧。"""
        out: List[bytes] = []
        while self._q and self._q[0][0] <= float(now):
            out.append(self._q.popleft()[1])
        return out


def extract_frames(buf: bytearray) -> List[bytes]:
    """从串口/流式字节缓冲中提取全部通过 CRC16 校验的 44 B 完整帧。

    遇到载荷中偶发的伪帧头 `0xAA 0x55` 时，仅滑过 2 字节继续寻帧，避免误删后续真实帧。
    """
    frames: List[bytes] = []
    while len(buf) >= FRAME_SIZE:
        idx = buf.find(MAGIC)
        if idx < 0:
            # 保留末尾 1 字节以防 0xAA 跨读包边界
            if len(buf) > 1:
                del buf[:-1]
            break
        if idx > 0:
            del buf[:idx]
        if len(buf) < FRAME_SIZE:
            break
        cand = bytes(buf[:FRAME_SIZE])
        if decode_packet(cand) is not None:
            frames.append(cand)
            del buf[:FRAME_SIZE]
        else:
            # 伪帧头或损坏帧：仅滑过 2 B 继续搜索
            del buf[:2]
    return frames


def pack_b_status(
    seq_id: int,
    t_send: float,
    *,
    ready: bool = False,
    feasible: bool = False,
    rel_xy: float = 0.0,
    spd_xy: float = 0.0,
    sigma_abs: float = 0.0,
    sigma_rel: float = 0.0,
    formation_start: bool = False,
    formation_abort: bool = False,
    caught: bool = False,
    msg_type: int = MSG_B_STATUS,
) -> TelemetryPacket:
    """将 B→A 协同状态/事件打包为 44 B 标准 TelemetryPacket。"""
    flags = (
        (B_FLAG_READY if ready else 0)
        | (B_FLAG_FEASIBLE if feasible else 0)
        | (B_FLAG_FORMATION_START if formation_start else 0)
        | (B_FLAG_CAUGHT if caught else 0)
    )
    return TelemetryPacket(
        seq_id=seq_id,
        msg_type=msg_type,
        phase_code=flags,
        t_send=float(t_send),
        pos_ned=(float(rel_xy), float(spd_xy), float(sigma_abs)),
        vel_ned=(float(sigma_rel), 1.0 if formation_abort else 0.0, 0.0),
        m_hat_kg=0.0,
        t_rel_offset_s=0.0,
    )


def unpack_b_status(pkt: TelemetryPacket) -> Dict[str, object]:
    """解包 B→A 协同状态/事件帧。"""
    flags = int(pkt.phase_code) & 0x0F
    return {
        'ready': bool(flags & B_FLAG_READY),
        'feasible': bool(flags & B_FLAG_FEASIBLE),
        'formation_start': bool(flags & B_FLAG_FORMATION_START),
        'caught': bool(flags & B_FLAG_CAUGHT),
        'formation_abort': float(pkt.vel_ned[1]) >= 0.5,
        'rel_xy': float(pkt.pos_ned[0]),
        'spd_xy': float(pkt.pos_ned[1]),
        'sigma_abs': float(pkt.pos_ned[2]),
        'sigma_rel': float(pkt.vel_ned[0]),
        'stamp': float(pkt.t_send),
    }


def required_release_lead(
    d_max: float,
    tau_servo_mean: float = 0.06,
    t_burst: float = 0.12,
    t_margin: float = 0.05,
) -> float:
    """论文 §3.2 闭式释放提前量下界：release_lead > d_max + max(τ_servo, T_burst) + T_margin。"""
    return float(d_max) + max(float(tau_servo_mean), float(t_burst)) + float(t_margin)


def required_released_timeout_offset(
    d_max: float,
    delta_tau_servo: float = 0.05,
    t_burst: float = 0.12,
) -> float:
    """B 机等待 RELEASED 突发帧的最小安全超时偏移：Δτ_servo + T_burst + d_max。

    保证即便物理脱扣发生在最晚时刻 t0_sched + Δτ_servo、前 K-1 帧全丢、
    第 K 帧以最大单向延迟 d_max 到达，也能在超时熔断前被有效接收。
    """
    return max(0.0, float(delta_tau_servo)) + max(0.0, float(t_burst)) + max(0.0, float(d_max))


def deadline_event_delivery_prob(
    p_loss: float,
    k_burst: int,
    budget_s: float,
    d_max: float,
    burst_dt_s: float = 0.03,
) -> Tuple[int, float]:
    """计算截止时间预算 `budget_s` 内可及时送达的有效帧数 K_eff 与事件送达概率 1 - p_loss^{K_eff}。"""
    p = min(1.0, max(0.0, float(p_loss)))
    k_max = max(1, int(k_burst))
    if float(budget_s) < float(d_max):
        return 0, 0.0
    dt = max(1e-6, float(burst_dt_s))
    k_eff = min(k_max, int(math.floor((float(budget_s) - float(d_max)) / dt + 1e-9)) + 1)
    return k_eff, 1.0 - (p ** k_eff)


def _selftest() -> bool:
    pkt = TelemetryPacket(
        seq_id=42, msg_type=MSG_COMMIT, phase_code=3, t_send=100.25,
        pos_ned=(1.2, -0.4, -3.25), vel_ned=(1.0, 0.0, 0.0),
        m_hat_kg=0.312, t_rel_offset_s=0.400,
    )
    raw = encode_packet(pkt)
    assert len(raw) == 44, f'frame size={len(raw)}'
    dec = decode_packet(raw)
    assert dec is not None and dec.seq_id == 42 and dec.msg_type == MSG_COMMIT
    assert abs(dec.m_hat_kg - 0.312) < 1e-6 and abs(dec.t_rel_offset_s - 0.400) < 1e-6
    # 位翻转 CRC 拦截
    bad = bytearray(raw)
    bad[10] ^= 0x01
    assert decode_packet(bytes(bad)) is None
    # K=5 突发冗余 + 幂等去重
    tx = BurstRedundancySender(k_burst=5, burst_dt_s=0.03)
    rx = IdempotentReceiver()
    f0 = tx.trigger_event(10.0, MSG_RELEASED, 4, (0, 0, -3.2), (1, 0, 0), 0.3, 0.0)
    _, _, is_new0 = rx.receive(f0, 10.08)
    assert is_new0 is True
    f1 = tx.poll_burst(10.031)
    assert f1 is not None
    _, _, is_new1 = rx.receive(f1, 10.11)
    assert is_new1 is False and rx.dup_event_count == 1
    assert abs(required_release_lead(0.20, 0.06, 0.12, 0.05) - 0.37) < 1e-9
    assert abs(required_released_timeout_offset(0.20, 0.05, 0.12) - 0.37) < 1e-9
    k_eff_ok, p_deliv_ok = deadline_event_delivery_prob(0.30, 5, budget_s=0.32, d_max=0.20, burst_dt_s=0.03)
    assert k_eff_ok == 5 and abs(p_deliv_ok - (1.0 - 0.30 ** 5)) < 1e-9
    k_eff_tight, _ = deadline_event_delivery_prob(0.30, 5, budget_s=0.20, d_max=0.20, burst_dt_s=0.03)
    assert k_eff_tight == 1
    # 伪帧头 0xAA55 + 粘包流式提取
    bs_pkt = pack_b_status(
        seq_id=7, t_send=20.5, ready=True, feasible=True,
        rel_xy=0.04, spd_xy=0.12, sigma_abs=0.05, sigma_rel=0.03,
        formation_start=True, formation_abort=False, caught=False,
        msg_type=MSG_B_EVENT,
    )
    bs_raw = encode_packet(bs_pkt)
    stream = bytearray(b'\x00\xAA\x55junk_prefix' + raw + b'\xAA\x55\x01\x02' + bs_raw + b'\xAA')
    got = extract_frames(stream)
    assert len(got) == 2 and got[0] == raw and got[1] == bs_raw
    assert bytes(stream) == b'\xAA'
    unpacked = unpack_b_status(decode_packet(got[1]))
    assert unpacked['ready'] is True and unpacked['feasible'] is True
    assert unpacked['formation_start'] is True and unpacked['formation_abort'] is False
    assert abs(unpacked['rel_xy'] - 0.04) < 1e-5 and abs(unpacked['sigma_rel'] - 0.03) < 1e-5
    print('telemetry_codec 自测通过 (44B + CRC16 + K=5 幂等去重 + 双向 B_STATUS + 伪帧头滑窗)')
    return True


if __name__ == '__main__':
    raise SystemExit(0 if _selftest() else 1)
