#!/usr/bin/env python3
"""bench_telemetry_radio.py —— 44 B 点对点数传原生延迟与 K=1/3/5 丢包冗余台架标定脚本（零 ROS 依赖）。

对应论文实验一 ②（docs/PAPER_SPEC.md §2.2–2.3 & §3.2）与 PROGRESS_PLAN.md S2：
- 严格复用 `payload_catch.telemetry_codec`（44 B 定长二进制帧 + CRC16 + BurstRedundancySender
  + IdempotentReceiver + required_release_lead）；
- 支持：
  1. `--mock`：离线闭环自测（走真实 44 B 编解码 + DelayDropFIFO 模拟 115200 bps 串口/空口）；
  2. `--mode udp-loopback`：本机真实 UDP 44 B 环回基准测试；
  3. `--mode serial-tx` / `--mode serial-rx` / `--mode serial-loopback`：真实 USB-TTL 串口对测
     （配合起飞前 Chrony 对时 `|Δt_clk| < 1 ms` 计算真实单向延迟直方图与 99% 分位 d_max）；
  4. `--input-csv <path>`：离线重算历史采集帧日志。
- 自动核算论文 §3.2 闭式释放提前量边界：
  `release_lead > d_max + max(τ̄_servo, T_burst) + T_margin`。
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import re
import socket
import subprocess
import sys
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from payload_catch import telemetry_codec as tc  # noqa: E402


def setup_pub_style() -> None:
    """配置与论文仿真图一致的白底 300 dpi 期刊矢量图风格。"""
    plt.rcParams.update({
        'font.family': 'sans-serif',
        'font.sans-serif': ['DejaVu Sans', 'Arial', 'Helvetica'],
        'mathtext.fontset': 'dejavusans',
        'axes.edgecolor': '#333333',
        'axes.linewidth': 0.9,
        'axes.titlesize': 11,
        'axes.titleweight': 'bold',
        'axes.labelsize': 10,
        'xtick.labelsize': 9,
        'ytick.labelsize': 9,
        'legend.fontsize': 8.3,
        'legend.frameon': True,
        'legend.framealpha': 0.92,
        'legend.edgecolor': '#CCCCCC',
        'grid.color': '#D9D9D9',
        'grid.linestyle': '--',
        'grid.linewidth': 0.65,
        'figure.facecolor': 'white',
        'axes.facecolor': 'white',
        'savefig.facecolor': 'white',
        'savefig.dpi': 300,
        'pdf.fonttype': 42,
        'ps.fonttype': 42,
    })


def extract_frames_from_buffer(buf: bytearray) -> List[bytes]:
    """按 2 字节帧头 MAGIC (0xAA 0x55) 从串口字节流同步切分 44 B 候选帧（处理断包/粘包/噪声）。"""
    frames: List[bytes] = []
    while len(buf) >= tc.FRAME_SIZE:
        idx = buf.find(tc.MAGIC)
        if idx < 0:
            # 保留最后 1 字节以防 0xAA 恰在末尾
            del buf[:-1]
            break
        if idx > 0:
            del buf[:idx]
        if len(buf) < tc.FRAME_SIZE:
            break
        candidate = bytes(buf[:tc.FRAME_SIZE])
        if tc.decode_packet(candidate) is not None:
            frames.append(candidate)
            del buf[:tc.FRAME_SIZE]
        else:
            # CRC 失败或伪帧头：跳过 1 字节继续搜寻下一个同步字
            del buf[:1]
    return frames


def probe_chrony_offset_ms() -> Optional[float]:
    """尝试读取本机 `chronyc tracking` 时钟偏移（毫秒）；不可用时返回 None。"""
    try:
        proc = subprocess.run(
            ['chronyc', 'tracking'],
            capture_output=True,
            text=True,
            timeout=1.5,
            check=False,
        )
        if proc.returncode != 0:
            return None
        m = re.search(r'System time\s*:\s*([0-9.]+)\s+seconds\s+(fast|slow)', proc.stdout)
        if not m:
            return None
        val_ms = float(m.group(1)) * 1000.0
        return val_ms if m.group(2) == 'fast' else -val_ms
    except Exception:  # noqa: BLE001
        return None


def evaluate_burst_redundancy(
    loss_rates: Sequence[float],
    k_values: Sequence[int] = (1, 3, 5),
    n_events: int = 300,
    burst_dt_s: float = 0.03,
    base_delay_s: float = 0.06,
    seed: int = 2026,
) -> Dict[str, Any]:
    """基于 telemetry_codec 评估 K=1/3/5 事件帧在不同单帧丢包率下的可靠到达率与幂等去重。"""
    out: Dict[str, Any] = {'loss_rates': [float(p) for p in loss_rates], 'by_k': {}}
    for k in k_values:
        rows = []
        for idx, p_loss in enumerate(loss_rates):
            tx = tc.BurstRedundancySender(k_burst=k, burst_dt_s=burst_dt_s)
            fifo = tc.DelayDropFIFO(
                delay_s=base_delay_s, jitter_s=0.01, drop_prob=float(p_loss), seed=seed + k * 100 + idx
            )
            rx = tc.IdempotentReceiver(max_age_s=2.0)
            delivered = 0
            for ev in range(n_events):
                t0 = ev * 1.0
                f0 = tx.trigger_event(t0, tc.MSG_COMMIT, 3, (0.0, 0.0, -3.25), (1.0, 0.0, 0.0), 0.20, 0.40)
                fifo.push(f0, t0)
                for step in range(1, k):
                    t_step = t0 + step * burst_dt_s
                    fk = tx.poll_burst(t_step + 1e-4)
                    if fk is not None:
                        fifo.push(fk, t_step)
                got_new = 0
                for raw in fifo.pop_ready(t0 + 0.8):
                    pkt, _, is_new = rx.receive(raw, t0 + base_delay_s + 0.05)
                    if pkt is not None and is_new:
                        got_new += 1
                if got_new == 1:
                    delivered += 1
            emp = delivered / max(1, n_events)
            theo = 1.0 - (float(p_loss) ** int(k))
            rows.append({
                'loss_rate': float(p_loss),
                'n_events': int(n_events),
                'delivered_events': int(delivered),
                'empirical_delivery_rate': float(emp),
                'theoretical_delivery_rate': float(theo),
                'dup_ignored': int(rx.dup_event_count),
            })
        out['by_k'][str(int(k))] = rows
    return out


def compute_radio_stats(
    latencies_s: Sequence[float],
    tx_frames: int,
    rx_valid_frames: int,
    bad_crc_frames: int,
    rate_hz: float,
    burst_eval: Optional[Dict[str, Any]] = None,
    tau_servo_mean_s: float = 0.06,
    t_burst_s: float = 0.12,
    t_margin_s: float = 0.05,
    chrony_offset_ms: Optional[float] = None,
    max_static_loss_pct: float = 2.0,
) -> Dict[str, Any]:
    """汇总 44 B 数传原生延迟、丢包率并自动校验闭式释放提前量边界。"""
    if not latencies_s:
        raise ValueError('无有效数传延迟样本，无法计算统计量')
    arr = np.asarray(latencies_s, dtype=float)
    arr = arr[np.isfinite(arr) & (arr >= 0.0)]
    if arr.size == 0:
        raise ValueError('有效非负延迟样本为空')

    tx_n = max(int(tx_frames), int(rx_valid_frames))
    loss_rate = max(0.0, 1.0 - (int(rx_valid_frames) / max(1, tx_n)))
    loss_pct = 100.0 * loss_rate

    mean_s = float(np.mean(arr))
    std_s = float(np.std(arr, ddof=1)) if arr.size > 1 else 0.0
    median_s = float(np.median(arr))
    min_s = float(np.min(arr))
    max_s = float(np.max(arr))
    p95_s = float(np.percentile(arr, 95))
    p99_s = float(np.percentile(arr, 99))

    req_lead_s = tc.required_release_lead(
        d_max=p99_s,
        tau_servo_mean=tau_servo_mean_s,
        t_burst=t_burst_s,
        t_margin=t_margin_s,
    )
    # 同时校验在实验二最严苛阶梯延迟 d_max=0.20 s 时的提前量
    req_lead_d20_s = tc.required_release_lead(
        d_max=max(0.20, p99_s),
        tau_servo_mean=tau_servo_mean_s,
        t_burst=t_burst_s,
        t_margin=t_margin_s,
    )
    recommended_release_lead_s = round(math.ceil((req_lead_d20_s + 0.02) * 100.0) / 100.0, 2)

    return {
        'generated_at_utc': datetime.now(timezone.utc).isoformat(),
        'frame_size_bytes': tc.FRAME_SIZE,
        'rate_hz': float(rate_hz),
        'tx_frames': int(tx_n),
        'rx_valid_frames': int(rx_valid_frames),
        'bad_crc_frames': int(bad_crc_frames),
        'loss_rate': float(loss_rate),
        'loss_rate_pct': float(loss_pct),
        'max_static_loss_pct': float(max_static_loss_pct),
        'meets_loss_target': bool(loss_pct < max_static_loss_pct),
        'chrony_offset_ms': chrony_offset_ms,
        'latency_mean_s': mean_s,
        'latency_std_s': std_s,
        'latency_median_s': median_s,
        'latency_min_s': min_s,
        'latency_p95_s': p95_s,
        'latency_p99_s': p99_s,
        'd_max_s': p99_s,
        'latency_max_s': max_s,
        'release_lead_check': {
            'tau_servo_mean_s': float(tau_servo_mean_s),
            't_burst_s': float(t_burst_s),
            't_margin_s': float(t_margin_s),
            'required_lead_native_s': float(req_lead_s),
            'required_lead_at_d20_s': float(req_lead_d20_s),
            'recommended_release_lead_s': float(recommended_release_lead_s),
        },
        'burst_k_evaluation': burst_eval or {},
    }


def run_mock_radio_bench(
    duration_s: float = 60.0,
    rate_hz: float = 20.0,
    base_delay_s: float = 0.058,
    jitter_s: float = 0.014,
    drop_prob: float = 0.008,
    seed: int = 2026,
) -> Tuple[List[Dict[str, Any]], int, int, int]:
    """离线 44 B 真实编解码 + 模拟串口/空口延迟抖动与丢包闭环。"""
    rng = np.random.default_rng(int(seed))
    n_frames = max(50, int(round(duration_s * rate_hz)))
    dt = 1.0 / max(1.0, float(rate_hz))
    base_t = 1700000000.0
    rx = tc.IdempotentReceiver(max_age_s=2.0)

    records: List[Dict[str, Any]] = []
    rx_valid = 0
    bad_crc = 0

    for i in range(n_frames):
        t_send = base_t + i * dt
        pkt = tc.TelemetryPacket(
            seq_id=(i + 1) & 0xFFFF,
            msg_type=tc.MSG_STATE,
            phase_code=2,
            t_send=t_send,
            pos_ned=(0.05 * i * dt, 0.0, -3.25),
            vel_ned=(1.0, 0.0, 0.0),
            m_hat_kg=0.20,
            t_rel_offset_s=0.0,
        )
        raw = tc.encode_packet(pkt)
        assert len(raw) == tc.FRAME_SIZE
        # 模拟无线静置丢包
        if float(rng.random()) < drop_prob:
            continue
        # 模拟极偶发位翻转（约 0.1%）验证 CRC16 拦截
        if float(rng.random()) < 0.001:
            corrupted = bytearray(raw)
            corrupted[12] ^= 0x04
            dec, _, _ = rx.receive(bytes(corrupted), t_send + base_delay_s)
            assert dec is None
            bad_crc += 1
            continue
        # 模拟 115200 bps 串口打包 + 433/915 MHz 半双工空口右偏延迟分布
        one_way = max(0.025, float(rng.normal(base_delay_s, jitter_s * 0.75) + rng.exponential(jitter_s * 0.45)))
        t_recv = t_send + one_way
        dec, age, _ = rx.receive(raw, t_recv)
        if dec is not None:
            rx_valid += 1
            records.append({
                'seq_id': dec.seq_id,
                'msg_type': dec.msg_type,
                't_send_s': dec.t_send,
                't_recv_s': t_recv,
                'latency_s': age,
            })

    return records, n_frames, rx_valid, bad_crc


def run_udp_loopback_bench(
    duration_s: float = 3.0,
    rate_hz: float = 20.0,
    host: str = '127.0.0.1',
    port: int = 0,
) -> Tuple[List[Dict[str, Any]], int, int, int]:
    """本机真实 UDP 套接字 44 B 帧环回测速（零硬件依赖）。"""
    sock_rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock_rx.bind((host, port))
    sock_rx.settimeout(0.05)
    bound_port = sock_rx.getsockname()[1]
    sock_tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    n_frames = max(10, int(round(duration_s * rate_hz)))
    dt = 1.0 / max(1.0, float(rate_hz))
    rx = tc.IdempotentReceiver(max_age_s=2.0)
    records: List[Dict[str, Any]] = []
    rx_valid = 0
    bad_crc = 0

    try:
        for i in range(n_frames):
            t_send = time.time()
            pkt = tc.TelemetryPacket(
                seq_id=(i + 1) & 0xFFFF,
                msg_type=tc.MSG_STATE,
                phase_code=1,
                t_send=t_send,
                pos_ned=(0.0, 0.0, -3.25),
                vel_ned=(1.0, 0.0, 0.0),
                m_hat_kg=0.20,
            )
            sock_tx.sendto(tc.encode_packet(pkt), (host, bound_port))
            try:
                data, _ = sock_rx.recvfrom(128)
                t_recv = time.time()
                dec, age, _ = rx.receive(data, t_recv)
                if dec is not None:
                    rx_valid += 1
                    records.append({
                        'seq_id': dec.seq_id,
                        'msg_type': dec.msg_type,
                        't_send_s': dec.t_send,
                        't_recv_s': t_recv,
                        'latency_s': age,
                    })
                else:
                    bad_crc += 1
            except socket.timeout:
                pass
            time.sleep(max(0.0, dt - (time.time() - t_send)))
    finally:
        sock_tx.close()
        sock_rx.close()
    return records, n_frames, rx_valid, bad_crc


def run_udp_peer_bench(
    mode: str,
    bind_host: str = '0.0.0.0',
    local_port: int = 15001,
    peer_host: str = '127.0.0.1',
    peer_port: int = 15001,
    duration_s: float = 60.0,
    rate_hz: float = 20.0,
) -> Tuple[List[Dict[str, Any]], int, int, int]:
    """跨机点对点 UDP（如 USB Mesh 数传电台）44 B 协议单向延迟与丢包实测。"""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind((bind_host, int(local_port)))
    sock.settimeout(0.05)

    dt = 1.0 / max(1.0, float(rate_hz))
    rx = tc.IdempotentReceiver(max_age_s=5.0)
    records: List[Dict[str, Any]] = []
    tx_n = 0
    rx_valid = 0
    bad_crc = 0

    t_start = time.monotonic()
    t_end = t_start + max(1.0, float(duration_s))
    next_tx = t_start

    try:
        if mode == 'udp-tx':
            while True:
                now_mono = time.monotonic()
                if now_mono >= t_end:
                    break
                if now_mono >= next_tx:
                    tx_n += 1
                    t_send = time.time()
                    pkt = tc.TelemetryPacket(
                        seq_id=tx_n & 0xFFFF,
                        msg_type=tc.MSG_STATE,
                        phase_code=1,
                        t_send=t_send,
                        pos_ned=(0.0, 0.0, -3.25),
                        vel_ned=(1.0, 0.0, 0.0),
                        m_hat_kg=0.20,
                    )
                    sock.sendto(tc.encode_packet(pkt), (peer_host, int(peer_port)))
                    next_tx += dt
                else:
                    time.sleep(min(0.005, next_tx - now_mono))
        elif mode == 'udp-rx':
            rx_deadline = t_end
            while time.monotonic() < rx_deadline:
                try:
                    data, _ = sock.recvfrom(256)
                except socket.timeout:
                    continue
                t_recv = time.time()
                dec, age, _ = rx.receive(data, t_recv)
                if dec is not None:
                    rx_valid += 1
                    records.append({
                        'seq_id': dec.seq_id,
                        'msg_type': dec.msg_type,
                        't_send_s': dec.t_send,
                        't_recv_s': t_recv,
                        'latency_s': age,
                    })
                else:
                    bad_crc += 1
    finally:
        sock.close()

    if mode == 'udp-rx' and records:
        seqs = [int(r['seq_id']) for r in records]
        tx_n = max(len(records), (max(seqs) - min(seqs) + 1) & 0xFFFF)
    return records, tx_n, rx_valid, bad_crc


def run_serial_bench(
    mode: str,
    port: str,
    baud: int,
    duration_s: float,
    rate_hz: float,
) -> Tuple[List[Dict[str, Any]], int, int, int]:
    """真实 USB-TTL 串口 44 B 数传单向发送/接收/环回测试。"""
    try:
        import serial  # type: ignore[import-not-found]
    except ImportError as exc:
        raise RuntimeError('串口实测需要安装 pyserial（pip install pyserial）') from exc

    ser = serial.Serial(port, baudrate=int(baud), timeout=0.02)
    rx = tc.IdempotentReceiver(max_age_s=5.0)
    buf = bytearray()
    records: List[Dict[str, Any]] = []
    tx_frames = 0
    rx_valid = 0
    bad_crc = 0

    t_start = time.monotonic()
    dt = 1.0 / max(1.0, float(rate_hz))
    next_tx = t_start
    seq = 0
    try:
        while (time.monotonic() - t_start) < duration_s:
            now_mono = time.monotonic()
            if mode in ('serial-tx', 'serial-loopback') and now_mono >= next_tx:
                seq = (seq + 1) & 0xFFFF
                pkt = tc.TelemetryPacket(
                    seq_id=seq,
                    msg_type=tc.MSG_STATE,
                    phase_code=1,
                    t_send=time.time(),
                    pos_ned=(0.0, 0.0, -3.25),
                    vel_ned=(1.0, 0.0, 0.0),
                    m_hat_kg=0.20,
                )
                ser.write(tc.encode_packet(pkt))
                tx_frames += 1
                next_tx += dt
            if mode in ('serial-rx', 'serial-loopback'):
                chunk = ser.read(256)
                if chunk:
                    t_recv = time.time()
                    buf.extend(chunk)
                    for raw in extract_frames_from_buffer(buf):
                        dec, age, _ = rx.receive(raw, t_recv)
                        if dec is not None:
                            rx_valid += 1
                            records.append({
                                'seq_id': dec.seq_id,
                                'msg_type': dec.msg_type,
                                't_send_s': dec.t_send,
                                't_recv_s': t_recv,
                                'latency_s': age,
                            })
                        else:
                            bad_crc += 1
            else:
                time.sleep(0.002)
    finally:
        ser.close()

    if mode == 'serial-rx' and records:
        # 接收端根据 seq_id 跨度估计发送总帧数
        seq_ids = [r['seq_id'] for r in records]
        span = ((seq_ids[-1] - seq_ids[0]) & 0xFFFF) + 1
        tx_frames = max(span, len(records))
    return records, tx_frames, rx_valid, bad_crc


def save_radio_csv(path: Path, records: Sequence[Dict[str, Any]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('w', encoding='utf-8', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['seq_id', 'msg_type', 't_send_s', 't_recv_s', 'latency_s'])
        for r in records:
            writer.writerow([
                r['seq_id'],
                r.get('msg_type', tc.MSG_STATE),
                f"{r['t_send_s']:.6f}",
                f"{r['t_recv_s']:.6f}",
                f"{r['latency_s']:.6f}",
            ])


def load_radio_csv(path: Path) -> Tuple[List[Dict[str, Any]], int]:
    records: List[Dict[str, Any]] = []
    with path.open('r', encoding='utf-8', newline='') as f:
        reader = csv.DictReader(f)
        for idx, row in enumerate(reader, start=1):
            seq_id = int(row.get('seq_id') or idx)
            t_send = float(row.get('t_send_s') or 0.0)
            t_recv = float(row.get('t_recv_s') or t_send)
            lat = float(row['latency_s']) if row.get('latency_s') not in (None, '') else max(0.0, t_recv - t_send)
            records.append({
                'seq_id': seq_id,
                'msg_type': int(row.get('msg_type') or tc.MSG_STATE),
                't_send_s': t_send,
                't_recv_s': t_recv,
                'latency_s': lat,
            })
    tx_est = len(records)
    if len(records) >= 2:
        span = ((records[-1]['seq_id'] - records[0]['seq_id']) & 0xFFFF) + 1
        tx_est = max(span, len(records))
    return records, tx_est


def plot_radio_benchmark(
    stats: Dict[str, Any],
    latencies_s: Sequence[float],
    out_stem: Path,
    is_mock: bool = False,
) -> List[Path]:
    """绘制期刊级 44 B 数传原生延迟 + K=1/3/5 事件到达率双联图。"""
    setup_pub_style()
    lat_ms = np.asarray(latencies_s, dtype=float) * 1000.0
    mean_ms = stats['latency_mean_s'] * 1000.0
    p99_ms = stats['latency_p99_s'] * 1000.0

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(9.4, 3.65))

    # (a) 单向延迟直方图 + 经验 CDF
    bins = max(12, min(32, int(round(math.sqrt(lat_ms.size)))))
    ax1.hist(lat_ms, bins=bins, density=True, color='#0072B2', alpha=0.65,
             edgecolor='white', linewidth=0.7, label=f'44 B frames (N={lat_ms.size})')
    ax1.axvline(mean_ms, color='#009E73', linestyle='-', linewidth=1.7,
                label=f'Mean = {mean_ms:.1f} ms')
    ax1.axvline(p99_ms, color='#D55E00', linestyle='--', linewidth=1.7,
                label=rf'$P_{{99}} = d_{{\max}} = {p99_ms:.1f}$ ms')
    ax1.set_xlabel('One-Way Telemetry Latency (ms)')
    ax1.set_ylabel('Probability Density (1/ms)')
    ax1.set_title(f"(a) 44 B Radio Latency (Loss = {stats['loss_rate_pct']:.2f}%)")
    ax1.grid(True, alpha=0.65)

    ax1_cdf = ax1.twinx()
    xs_sorted = np.sort(lat_ms)
    cdf = np.arange(1, xs_sorted.size + 1) / float(xs_sorted.size)
    ax1_cdf.plot(xs_sorted, cdf * 100.0, color='#333333', linewidth=1.4, linestyle='-.', label='Empirical CDF')
    ax1_cdf.set_ylabel('Cumulative Probability (%)')
    ax1_cdf.set_ylim(0, 112)
    y1_lo, y1_hi = ax1.get_ylim()
    ax1.set_ylim(y1_lo, y1_hi * 1.18)
    h1, l1 = ax1.get_legend_handles_labels()
    h2, l2 = ax1_cdf.get_legend_handles_labels()
    ax1.legend(h1 + h2, l1 + l2, loc='upper left', fontsize=7.4)

    # (b) K=1 / K=3 / K=5 事件帧可靠到达率对比
    burst_eval = stats.get('burst_k_evaluation', {})
    by_k = burst_eval.get('by_k', {})
    k_styles = {
        '1': ('#D55E00', 's', '--', 'K=1 (Single Frame)'),
        '3': ('#E69F00', '^', '-.', 'K=3 (Burst)'),
        '5': ('#0072B2', 'o', '-',  'K=5 (Proposed Burst)'),
    }
    for k_str, (color, marker, ls, label) in k_styles.items():
        rows = by_k.get(k_str, [])
        if not rows:
            continue
        xs = [r['loss_rate'] * 100.0 for r in rows]
        ys_emp = [r['empirical_delivery_rate'] * 100.0 for r in rows]
        ys_th = [r['theoretical_delivery_rate'] * 100.0 for r in rows]
        ax2.plot(xs, ys_emp, color=color, marker=marker, linestyle=ls, linewidth=1.9, markersize=5.5, label=label)
        ax2.plot(xs, ys_th, color=color, linestyle=':', linewidth=1.0, alpha=0.65)

    ax2.axhline(99.0, color='#009E73', linestyle=':', linewidth=1.2, label='99% Reliability Line')
    ax2.set_xlabel('Per-Frame Packet Loss Rate (%)')
    ax2.set_ylabel('Event Delivery Reliability (%)')
    ax2.set_ylim(75, 101.2)
    ax2.set_title('(b) Burst Redundancy Reliability (COMMIT/RELEASED)')
    ax2.grid(True, alpha=0.65)
    ax2.legend(loc='lower left', fontsize=7.6)

    if is_mock:
        fig.suptitle('44 B Point-to-Point Telemetry Calibration [MOCK SELF-TEST PREVIEW]', fontsize=10.5, color='#666666', y=1.02)
    fig.tight_layout()
    out_stem.parent.mkdir(parents=True, exist_ok=True)
    png_path = out_stem.with_suffix('.png')
    pdf_path = out_stem.with_suffix('.pdf')
    fig.savefig(png_path, dpi=300, bbox_inches='tight', pad_inches=0.06)
    fig.savefig(pdf_path, bbox_inches='tight', pad_inches=0.06)
    plt.close(fig)
    return [png_path, pdf_path]


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description='44 B 点对点数传原生延迟与 K=1/3/5 丢包冗余台架标定脚本',
    )
    p.add_argument('--mock', action='store_true', help='离线自测模式（不打开串口，用真实 44 B 编解码模拟空口）')
    p.add_argument('--mode', choices=('udp-loopback', 'udp-tx', 'udp-rx', 'serial-tx', 'serial-rx', 'serial-loopback'),
                   default='udp-loopback', help='实测或回环传输模式（与 --mock / --input-csv 互斥）')
    p.add_argument('--input-csv', type=Path, default=None, help='离线重算历史数传帧日志 CSV')
    p.add_argument('--port', type=str, default='/dev/ttyUSB0', help='USB-TTL 串口设备路径')
    p.add_argument('--baud', type=int, default=115200, help='串口波特率（论文标准 115200）')
    p.add_argument('--bind-host', type=str, default='0.0.0.0', help='UDP 模式本机绑定 IP（如 Mesh 网卡 IP）')
    p.add_argument('--local-port', type=int, default=15001, help='UDP 模式本机端口')
    p.add_argument('--peer-host', type=str, default='127.0.0.1', help='UDP 发送模式对端 IP（如 B 机 Mesh IP）')
    p.add_argument('--peer-port', type=int, default=15001, help='UDP 发送模式对端端口')
    p.add_argument('--duration-s', type=float, default=60.0, help='测试时长 (s)，论文建议静置 300 s')
    p.add_argument('--rate-hz', type=float, default=20.0, help='发送频率 (Hz)，论文标准 15–20 Hz')
    p.add_argument('--tau-servo-mean-s', type=float, default=0.06, help='用于核算 release_lead 的舵机平均延迟 (s)')
    p.add_argument('--seed', type=int, default=2026, help='--mock 随机种子')
    p.add_argument('--out-json', type=Path, default=None, help='标定汇总 JSON 输出路径')
    p.add_argument('--out-csv', type=Path, default=None, help='原始逐帧记录 CSV 保存路径')
    p.add_argument('--out-fig', type=Path, default=None, help='矢量图输出路径前缀')
    p.add_argument('--no-plot', action='store_true', help='跳过绘图仅输出 JSON')
    return p


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = build_arg_parser().parse_args(argv)
    is_mock = bool(args.mock)

    if is_mock:
        records, tx_n, rx_valid, bad_crc = run_mock_radio_bench(
            duration_s=args.duration_s, rate_hz=args.rate_hz, seed=args.seed
        )
        run_label = 'mock'
        default_json = ROOT / 'report' / 'bench_mock' / 'calib_radio_mock.json'
        default_fig = ROOT / 'report' / 'bench_mock' / 'fig_bench_radio_mock'
        default_csv = ROOT / 'report' / 'bench_mock' / 'calib_radio_mock.csv'
        chrony_ms = 0.25
    elif args.input_csv is not None:
        records, tx_n = load_radio_csv(args.input_csv)
        rx_valid = len(records)
        bad_crc = 0
        run_label = 'csv'
        default_json = ROOT / 'report' / 'calib_radio.json'
        default_fig = ROOT / 'report' / 'paper_figures' / 'fig_real_radio_latency'
        default_csv = None
        chrony_ms = None
    elif args.mode == 'udp-loopback':
        records, tx_n, rx_valid, bad_crc = run_udp_loopback_bench(
            duration_s=min(args.duration_s, 10.0), rate_hz=args.rate_hz
        )
        run_label = 'udp_loopback'
        default_json = ROOT / 'report' / 'bench_mock' / 'calib_radio_udp.json'
        default_fig = ROOT / 'report' / 'bench_mock' / 'fig_bench_radio_udp'
        default_csv = None
        chrony_ms = probe_chrony_offset_ms()
    elif args.mode in ('udp-tx', 'udp-rx'):
        records, tx_n, rx_valid, bad_crc = run_udp_peer_bench(
            mode=args.mode,
            bind_host=args.bind_host,
            local_port=args.local_port,
            peer_host=args.peer_host,
            peer_port=args.peer_port,
            duration_s=args.duration_s,
            rate_hz=args.rate_hz,
        )
        run_label = args.mode
        default_json = ROOT / 'report' / 'calib_radio.json'
        default_fig = ROOT / 'report' / 'paper_figures' / 'fig_real_radio_latency'
        default_csv = ROOT / 'report' / 'calib_radio_raw.csv'
        chrony_ms = probe_chrony_offset_ms()
    else:
        records, tx_n, rx_valid, bad_crc = run_serial_bench(
            mode=args.mode,
            port=args.port,
            baud=args.baud,
            duration_s=args.duration_s,
            rate_hz=args.rate_hz,
        )
        run_label = args.mode
        default_json = ROOT / 'report' / 'calib_radio.json'
        default_fig = ROOT / 'report' / 'paper_figures' / 'fig_real_radio_latency'
        default_csv = ROOT / 'report' / 'calib_radio_raw.csv'
        chrony_ms = probe_chrony_offset_ms()

    if args.mode in ('serial-tx', 'udp-tx') and not is_mock and args.input_csv is None:
        ep = f'{args.port}@{args.baud}' if args.mode == 'serial-tx' else f'{args.bind_host}:{args.local_port}->{args.peer_host}:{args.peer_port}'
        print(f'✅ 发送端完成：已发送 {tx_n} 帧 44 B 数据 ({ep}, {args.rate_hz:.1f} Hz)')
        return 0

    latencies = [float(r['latency_s']) for r in records]
    emp_loss = max(0.0, 1.0 - rx_valid / max(1, tx_n))
    loss_grid = sorted({round(emp_loss, 4), 0.05, 0.10, 0.15, 0.20})
    burst_eval = evaluate_burst_redundancy(
        loss_rates=loss_grid,
        k_values=(1, 3, 5),
        n_events=300,
        base_delay_s=float(np.mean(latencies)) if latencies else 0.06,
        seed=args.seed,
    )
    stats = compute_radio_stats(
        latencies_s=latencies,
        tx_frames=tx_n,
        rx_valid_frames=rx_valid,
        bad_crc_frames=bad_crc,
        rate_hz=args.rate_hz,
        burst_eval=burst_eval,
        tau_servo_mean_s=args.tau_servo_mean_s,
        chrony_offset_ms=chrony_ms,
    )
    stats['mode'] = run_label

    out_json = args.out_json or default_json
    out_fig = args.out_fig or default_fig
    out_csv = args.out_csv or default_csv

    if out_csv is not None:
        save_radio_csv(out_csv, records)
    out_json.parent.mkdir(parents=True, exist_ok=True)
    out_json.write_text(json.dumps(stats, indent=2, ensure_ascii=False) + '\n', encoding='utf-8')

    figs: List[Path] = []
    if not args.no_plot:
        figs = plot_radio_benchmark(stats, latencies, out_fig, is_mock=is_mock)

    lead_info = stats['release_lead_check']
    print(
        f'✅ 44 B 数传标定完成 ({run_label}): '
        f'rx={rx_valid}/{tx_n} (loss={stats["loss_rate_pct"]:.2f}%, bad_crc={bad_crc}), '
        f'mean={stats["latency_mean_s"]*1000:.2f}ms, P99(d_max)={stats["d_max_s"]*1000:.2f}ms, '
        f'req_lead={lead_info["required_lead_native_s"]:.3f}s (rec={lead_info["recommended_release_lead_s"]:.2f}s)'
    )
    print(f'   JSON → {out_json}')
    if figs:
        print(f'   FIG  → {figs[0]} & {figs[1]}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
