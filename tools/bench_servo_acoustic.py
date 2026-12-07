#!/usr/bin/env python3
"""bench_servo_acoustic.py —— A 机 360° 舵机定高落地声学脱扣延迟自动采数工具（零反光点、零 PWM 输出）。

v2 改进（彻底消除音频缓冲积压与鼠标/爪子轻响误触发）：
1. 独立后台线程实时消费 Windows `winmm.dll` 16 kHz PCM 音频流，绝不在等待用户输入期间积压旧缓冲。
2. 通过 SSH 在 A 机严格只读监听 `/sys/class/pwm/pwmchip2/pwm0/{enable,duty_cycle}`（零锁竞争、零 PWM 写入）：
   - 自动忽略 `1300 us` 反转复位与 `1500 us` 停转；
   - 检测到 `enable=1` 且脉宽命中 `--open-us`（默认 `1700±30 us`）瞬间记为 `t_cmd_rx`。
3. 触发后完整录满 `--record-s`（默认 3.0 s）真实音频窗口，再统一分析整段包络：
   - 先找全窗口最大撞击声峰值 `global_max`，再取首个超过 `max(abs_floor, 0.45 * global_max)` 的主撞击前沿，
     彻底免疫鼠标点击/舵机齿轮轻响提前误触发，同时避免误选二次弹跳；
   - 终端直观打印 0.1 s 步长的音量时间轴（带 `*` 标注检出时刻），肉眼 1 秒确认无误。
4. 扣除精确自由落体时间 `t_fall = sqrt(2H / g)` 与声传播时间 `d_mic / 343`，落盘
   `report/calib_servo_raw.csv`，结束时自动调用 `tools/bench_servo_latency.py` 生成 JSON 与 Fig. 3 矢量图。
"""
from __future__ import annotations

import argparse
from collections import deque
import csv
import ctypes
import math
import os
from pathlib import Path
import queue
import re
import shutil
import struct
import subprocess
import sys
import threading
import time
from typing import Deque, List, Optional, Sequence, Tuple

ROOT = Path(__file__).resolve().parents[1]
GRAVITY_MPS2 = 9.80665
SOUND_SPEED_MPS = 343.0

REMOTE_PWM_WATCHER = r"""
import sys, time
from pathlib import Path

open_ns = int(sys.argv[1]) * 1000
tol_ns = int(sys.argv[2]) * 1000
pwm = Path('/sys/class/pwm/pwmchip2/pwm0')
en_p = pwm / 'enable'
du_p = pwm / 'duty_cycle'

if not en_p.exists() or not du_p.exists():
    print('ERR pwm0 not exported', flush=True)
    sys.exit(2)

print('READY', flush=True)
active = False
while True:
    try:
        en = en_p.read_text().strip() == '1'
        du = int(du_p.read_text().strip()) if en else 0
    except Exception:
        time.sleep(0.002)
        continue
    is_open = en and abs(du - open_ns) <= tol_ns
    if is_open and not active:
        print(f'OPEN {du} {time.monotonic():.6f}', flush=True)
        active = True
    elif not is_open and active:
        print(f'OFF {du} {time.monotonic():.6f}', flush=True)
        active = False
    time.sleep(0.001)
"""


def compute_acoustic_latency(
    t_cmd_rx_s: float,
    t_hit_s: float,
    height_m: float,
    ssh_rtt_s: float = 0.003,
    mic_dist_m: float = 0.5,
) -> Tuple[float, float, float]:
    """根据定高声学撞击时刻计算精确舵机脱扣延迟，返回 (tau_servo_s, t_fall_s, t_sound_s)。"""
    if height_m <= 0.0:
        raise ValueError('height_m 必须大于 0')
    t_fall = math.sqrt(2.0 * float(height_m) / GRAVITY_MPS2)
    t_sound = max(0.0, float(mic_dist_m)) / SOUND_SPEED_MPS
    t_cmd_est = float(t_cmd_rx_s) - 0.5 * max(0.0, float(ssh_rtt_s))
    tau_servo = (float(t_hit_s) - t_sound) - t_cmd_est - t_fall
    return tau_servo, t_fall, t_sound


def analyze_impact_window(
    chunks: Sequence[Tuple[float, Sequence[int]]],
    sample_rate: int,
    t_cmd_rx: float,
    min_detect_s: float = 0.40,
    abs_floor: int = 1200,
    major_frac: float = 0.45,
) -> Tuple[Optional[Tuple[float, float, float, int]], List[Tuple[float, int]]]:
    """分析整段录制窗口，找到真实首次主撞击前沿时刻。

    返回 `(detection, bins_100ms)`：
    - `detection`: `(t_hit_s, snr_ratio, baseline_peak, global_max_peak)` 或 None
    - `bins_100ms`: 每 0.1 s 的最大幅值，用于终端可视化校验
    """
    # 整理成按时间有序的 (t_start, samples) 列表，只看 t_end > t_cmd_rx 的有效数据
    timeline: List[Tuple[float, Sequence[int]]] = []
    for t_end, smp in chunks:
        if not smp:
            continue
        dur = len(smp) / float(sample_rate)
        t_start = t_end - dur
        if t_end > t_cmd_rx:
            timeline.append((t_start, smp))
    timeline.sort(key=lambda item: item[0])

    # 生成 0.1 s 步长的峰值包络用于展示
    bin_map: dict[int, int] = {}
    base_peaks: List[int] = []
    detect_peaks: List[Tuple[float, int, Sequence[int]]] = []
    detect_start = t_cmd_rx + max(0.10, float(min_detect_s))
    base_end = t_cmd_rx + min(0.35, max(0.15, float(min_detect_s) - 0.05))

    for t_start, smp in timeline:
        dur = len(smp) / float(sample_rate)
        t_mid = t_start + 0.5 * dur
        rel_mid = t_mid - t_cmd_rx
        pk = max(abs(x) for x in smp)
        if rel_mid >= 0.0:
            b = int(rel_mid / 0.1)
            if pk > bin_map.get(b, 0):
                bin_map[b] = pk
        if t_start >= t_cmd_rx + 0.04 and (t_start + dur) <= base_end:
            base_peaks.append(pk)
        if (t_start + dur) >= detect_start:
            detect_peaks.append((t_start, pk, smp))

    max_bin = max(bin_map.keys()) if bin_map else 0
    bins_100ms = [(b * 0.1, bin_map.get(b, 0)) for b in range(0, max_bin + 1)]

    if not detect_peaks:
        return None, bins_100ms

    if base_peaks:
        sb = sorted(base_peaks)
        baseline_peak = float(sb[int(0.75 * (len(sb) - 1))])
    else:
        baseline_peak = float(min(pk for _, pk, _ in detect_peaks))

    global_max = max(pk for _, pk, _ in detect_peaks)
    major_thresh = max(float(abs_floor), float(major_frac) * float(global_max), 3.0 * baseline_peak)
    if global_max < max(float(abs_floor), 3.0 * baseline_peak):
        return None, bins_100ms

    # 找到首个达到主撞击阈值（>= 45% 全局最大峰值）的音频块
    hit_block_idx = next(
        (i for i, (_, pk, _) in enumerate(detect_peaks) if pk >= major_thresh),
        None,
    )
    if hit_block_idx is None:
        return None, bins_100ms

    # 在该块及前一块内回溯至上升沿前沿（>= max(abs_floor*0.6, 0.22*global_max, 2.5*baseline)）
    onset_thresh = max(float(abs_floor) * 0.6, 0.22 * float(global_max), 2.5 * baseline_peak)
    search_lo = max(0, hit_block_idx - 1)
    t_hit: Optional[float] = None
    for idx in range(search_lo, hit_block_idx + 1):
        t_start, _, smp = detect_peaks[idx]
        for s_idx, v in enumerate(smp):
            t_s = t_start + s_idx / float(sample_rate)
            if t_s >= detect_start and abs(v) >= onset_thresh:
                t_hit = t_s
                break
        if t_hit is not None:
            break

    if t_hit is None:
        t_hit = detect_peaks[hit_block_idx][0]

    snr = float(global_max) / max(1.0, baseline_peak)
    return (t_hit, snr, baseline_peak, global_max), bins_100ms


# ---------------- Windows winmm.dll 16 kHz 后台连续音频流 ----------------

class _WAVEFORMATEX(ctypes.Structure):
    _fields_ = [
        ('wFormatTag', ctypes.c_ushort),
        ('nChannels', ctypes.c_ushort),
        ('nSamplesPerSec', ctypes.c_uint),
        ('nAvgBytesPerSec', ctypes.c_uint),
        ('nBlockAlign', ctypes.c_ushort),
        ('wBitsPerSample', ctypes.c_ushort),
        ('cbSize', ctypes.c_ushort),
    ]


class _WAVEHDR(ctypes.Structure):
    _fields_ = [
        ('lpData', ctypes.c_char_p),
        ('dwBufferLength', ctypes.c_uint),
        ('dwBytesRecorded', ctypes.c_uint),
        ('dwUser', ctypes.c_size_t),
        ('dwFlags', ctypes.c_uint),
        ('dwLoops', ctypes.c_uint),
        ('lpNext', ctypes.c_void_p),
        ('reserved', ctypes.c_size_t),
    ]


class ContinuousWinMic:
    """后台线程持续消费的 Windows 16 kHz 麦克风流（绝不积压陈旧缓冲）。"""

    WHDR_DONE = 0x00000001

    def __init__(self, sample_rate: int = 16000, chunk_ms: int = 20, num_buffers: int = 12, keep_s: float = 6.0):
        if os.name != 'nt':
            raise RuntimeError('ContinuousWinMic 仅支持 Windows 运行（请在电脑 PowerShell 中运行）')
        self.winmm = ctypes.windll.winmm
        if self.winmm.waveInGetNumDevs() < 1:
            raise RuntimeError('未检测到可用麦克风输入设备')
        self.sample_rate = int(sample_rate)
        self.chunk_samples = max(160, int(self.sample_rate * chunk_ms / 1000))
        self.chunk_bytes = self.chunk_samples * 2
        self.num_buffers = int(num_buffers)
        self.hwi = ctypes.c_void_p()
        self._bufs = []
        self._hdrs = []
        self._opened = False
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._ring: Deque[Tuple[float, Tuple[int, ...]]] = deque(
            maxlen=max(50, int(keep_s * 1000 / chunk_ms))
        )
        self._thread: Optional[threading.Thread] = None

    def __enter__(self) -> 'ContinuousWinMic':
        fmt = _WAVEFORMATEX(1, 1, self.sample_rate, self.sample_rate * 2, 2, 16, 0)
        rc = self.winmm.waveInOpen(ctypes.byref(self.hwi), 0xFFFFFFFF, ctypes.byref(fmt), 0, 0, 0)
        if rc != 0:
            raise RuntimeError(f'无法打开 Windows 默认麦克风 (waveInOpen rc={rc})')
        self._opened = True
        for _ in range(self.num_buffers):
            buf = ctypes.create_string_buffer(self.chunk_bytes)
            hdr = _WAVEHDR(ctypes.cast(buf, ctypes.c_char_p), self.chunk_bytes, 0, 0, 0, 0, None, 0)
            if self.winmm.waveInPrepareHeader(self.hwi, ctypes.byref(hdr), ctypes.sizeof(hdr)) != 0:
                self.close()
                raise RuntimeError('waveInPrepareHeader 失败')
            if self.winmm.waveInAddBuffer(self.hwi, ctypes.byref(hdr), ctypes.sizeof(hdr)) != 0:
                self.close()
                raise RuntimeError('waveInAddBuffer 失败')
            self._bufs.append(buf)
            self._hdrs.append(hdr)
        if self.winmm.waveInStart(self.hwi) != 0:
            self.close()
            raise RuntimeError('waveInStart 失败')
        self._stop.clear()
        self._thread = threading.Thread(target=self._pump, daemon=True)
        self._thread.start()
        return self

    def _pump(self) -> None:
        idx = 0
        while not self._stop.is_set():
            hdr = self._hdrs[idx]
            buf = self._bufs[idx]
            if not (hdr.dwFlags & self.WHDR_DONE):
                time.sleep(0.001)
                continue
            t_end = time.perf_counter()
            n_bytes = int(hdr.dwBytesRecorded)
            if n_bytes >= 2:
                raw = buf.raw[:n_bytes]
                samples = struct.unpack('<' + str(n_bytes // 2) + 'h', raw)
                with self._lock:
                    self._ring.append((t_end, samples))
            hdr.dwBytesRecorded = 0
            hdr.dwFlags &= ~self.WHDR_DONE
            if not self._stop.is_set():
                self.winmm.waveInAddBuffer(self.hwi, ctypes.byref(hdr), ctypes.sizeof(hdr))
            idx = (idx + 1) % self.num_buffers

    def snapshot_since(self, t_start: float) -> List[Tuple[float, Tuple[int, ...]]]:
        with self._lock:
            return [(te, smp) for (te, smp) in self._ring if te >= t_start]

    def latest_peak(self) -> int:
        with self._lock:
            if not self._ring:
                return 0
            _, smp = self._ring[-1]
            return max((abs(x) for x in smp), default=0)

    def close(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=0.5)
        if not self._opened:
            return
        self._opened = False
        try:
            self.winmm.waveInStop(self.hwi)
            self.winmm.waveInReset(self.hwi)
            for hdr in self._hdrs:
                self.winmm.waveInUnprepareHeader(self.hwi, ctypes.byref(hdr), ctypes.sizeof(hdr))
            self.winmm.waveInClose(self.hwi)
        except Exception:
            pass

    def __exit__(self, *args) -> None:
        self.close()


# ---------------- SSH 只读 PWM 状态监听 ----------------

def find_ssh_exe() -> str:
    ssh = shutil.which('ssh')
    if not ssh and os.name == 'nt':
        cand = Path(os.environ.get('WINDIR', r'C:\Windows')) / 'System32/OpenSSH/ssh.exe'
        if cand.is_file():
            ssh = str(cand)
    if not ssh:
        raise RuntimeError('找不到 OpenSSH 客户端 (ssh.exe)')
    return ssh


def measure_ssh_rtt(host: str) -> float:
    if os.name == 'nt':
        p = subprocess.run(['ping', '-n', '3', '-w', '400', host], capture_output=True, text=True)
        ms_vals = [float(x) for x in re.findall(r'[=<]\s*(\d+(?:\.\d+)?)\s*ms', p.stdout)]
        if ms_vals:
            return min(0.020, (sum(ms_vals) / len(ms_vals)) / 1000.0)
    return 0.003


class RemotePwmWatcher:
    """通过 SSH 在 A 机只读监听 pwm0/enable + duty_cycle 边沿（零写入、零抢锁）。"""

    def __init__(self, host: str, user: str, key: str, alias: str, open_us: int = 1700, tol_us: int = 30, bind_ip: str = ''):
        ssh = find_ssh_exe()
        cmd = [
            ssh, '-T',
            '-o', 'BatchMode=yes',
            '-o', 'StrictHostKeyChecking=yes',
            '-o', 'ConnectTimeout=8',
            '-o', 'ServerAliveInterval=5',
            '-i', key,
            '-o', f'HostKeyAlias={alias}',
        ]
        if bind_ip:
            cmd.extend(['-b', bind_ip])
        cmd.extend([f'{user}@{host}', f'python3 -u - {open_us} {tol_us}'])
        self.proc = subprocess.Popen(
            cmd,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            encoding='utf-8',
            bufsize=1,
        )
        assert self.proc.stdin is not None
        self.proc.stdin.write(REMOTE_PWM_WATCHER)
        self.proc.stdin.close()

        self.events: 'queue.Queue[Tuple[str, float, str]]' = queue.Queue()
        self._ready = threading.Event()
        self._error: Optional[str] = None
        threading.Thread(target=self._reader, daemon=True).start()
        if not self._ready.wait(timeout=10.0):
            err = self._error or (self.proc.stderr.read().strip() if self.proc.stderr else '')
            self.close()
            raise RuntimeError(f'无法启动 A 机只读 PWM 监听器：{err or "超时"}')
        if self._error:
            self.close()
            raise RuntimeError(f'A 机只读 PWM 监听器报错：{self._error}')

    def _reader(self) -> None:
        assert self.proc.stdout is not None
        for line in self.proc.stdout:
            t_rx = time.perf_counter()
            s = line.strip()
            if not s:
                continue
            if s == 'READY':
                self._ready.set()
            elif s.startswith('ERR '):
                self._error = s[4:]
                self._ready.set()
            elif s.startswith('OPEN '):
                self.events.put(('OPEN', t_rx, s))
            elif s.startswith('OFF '):
                self.events.put(('OFF', t_rx, s))
        if not self._ready.is_set():
            self._error = 'SSH 提前退出'
            self._ready.set()

    def drain(self) -> None:
        while True:
            try:
                self.events.get_nowait()
            except queue.Empty:
                break

    def wait_for_open(self) -> Tuple[float, str]:
        while True:
            if self.proc.poll() is not None:
                raise RuntimeError('与 A 机的 SSH 只读监听连接已断开')
            try:
                kind, t_rx, raw = self.events.get(timeout=0.2)
            except queue.Empty:
                continue
            if kind == 'OPEN':
                return t_rx, raw

    def close(self) -> None:
        try:
            self.proc.terminate()
            self.proc.wait(timeout=2)
        except Exception:
            try:
                self.proc.kill()
            except Exception:
                pass


# ---------------- 终端可视化与主流程 ----------------

def format_envelope_bar(bins_100ms: Sequence[Tuple[float, int]], hit_rel_s: Optional[float]) -> str:
    """将每 0.1 s 的峰值压缩为 1 行直观音量时间轴，用 `*` 标注检出时刻。"""
    if not bins_100ms:
        return ''
    mx = max(pk for _, pk in bins_100ms) or 1
    levels = ' .:-=+*#%@'
    hit_bin = int(hit_rel_s / 0.1) if hit_rel_s is not None and hit_rel_s >= 0 else -1
    chars = []
    for idx, (_, pk) in enumerate(bins_100ms):
        if idx == hit_bin:
            chars.append('▼')
        else:
            lvl = min(len(levels) - 1, int(round(pk / mx * (len(levels) - 1))))
            chars.append(levels[lvl])
    return f'0.0s |{"".join(chars)}| {len(bins_100ms)*0.1:.1f}s (▼=检出落地)'


def load_existing_rows(csv_path: Path) -> List[dict]:
    if not csv_path.exists():
        return []
    with csv_path.open('r', encoding='utf-8', newline='') as f:
        return list(csv.DictReader(f))


def append_row(csv_path: Path, row: dict) -> None:
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    need_header = not csv_path.exists() or csv_path.stat().st_size == 0
    fields = ['trial', 't_cmd_s', 't_detach_s', 'latency_s', 'mass_g', 'valid', 'note']
    with csv_path.open('a', encoding='utf-8', newline='') as f:
        w = csv.DictWriter(f, fieldnames=fields)
        if need_header:
            w.writeheader()
        w.writerow(row)


def run_mic_test(duration_s: float = 4.0, abs_floor: int = 1200) -> int:
    print(f'🎤 麦克风灵敏度测试（持续 {duration_s:.1f} 秒）：')
    print('   前 1.5 秒请保持安静测本底，后 2.5 秒请放一次载荷/轻敲桌面！')
    base_peaks: List[int] = []
    max_peak = 0
    with ContinuousWinMic() as mic:
        t0 = time.perf_counter()
        while True:
            time.sleep(0.03)
            elapsed = time.perf_counter() - t0
            peak = mic.latest_peak()
            if elapsed <= 1.5:
                base_peaks.append(peak)
            elif peak > max_peak:
                max_peak = peak
            bar = '#' * min(40, int(peak / 500))
            phase = '测本底' if elapsed <= 1.5 else '请敲击!'
            sys.stdout.write(f'\r  [{elapsed:4.1f}s {phase}] peak={peak:5d} |{bar:<40}|')
            sys.stdout.flush()
            if elapsed >= duration_s:
                break
    print()
    base_p75 = sorted(base_peaks)[int(0.75 * (len(base_peaks) - 1))] if base_peaks else 0
    print(f'✅ 本底峰值(P75)={base_p75}，敲击最大峰值={max_peak}，当前绝对下限={abs_floor}')
    if max_peak < 100:
        print('⚠️  警告：麦克风峰值极低，请检查系统麦克风是否静音！')
        return 1
    if max_peak <= abs_floor:
        print(f'⚠️  建议加参数：--abs-floor {max(300, int(max_peak * 0.4))}')
    else:
        print(f'✅ 信噪比良好（{max_peak / max(1, base_p75):.1f}x），可以直接开始采数！')
    return 0


def run_finalize(csv_path: Path, out_json: Path, out_fig: Path) -> int:
    cmd = [
        sys.executable,
        str(ROOT / 'tools' / 'bench_servo_latency.py'),
        '--input-csv', str(csv_path),
        '--servo-mode', 'timed_360',
        '--max-valid-s', '5.0',
        '--out-json', str(out_json),
        '--out-fig', str(out_fig),
    ]
    print('\n📊 正在调用 bench_servo_latency.py 生成标定 JSON 与论文矢量图...')
    return subprocess.run(cmd).returncode


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description='A 机 360° 舵机定高落地声学脱扣延迟自动采数工具 v2（零反光点、零 PWM 写入、全窗主峰防误触）'
    )
    p.add_argument('--test-mic', action='store_true', help='仅测试电脑麦克风收音灵敏度与本底噪声')
    p.add_argument('--height-cm', type=float, default=None, help='载荷底部到下方硬面的垂直高度 (cm)，如 85.9')
    p.add_argument('--mass-g', type=float, default=97.0, help='初始载荷实称质量 (g)，默认 97（途中可用 m 191 / m 282 切换）')
    p.add_argument('--target-trials', type=int, default=30, help='目标总有效样本数（默认 30，建议 97/191/282g 各 10 次）')
    p.add_argument('--open-us', type=int, default=1700, help='开锁脉宽 (us)，默认 1700')
    p.add_argument('--tol-us', type=int, default=30, help='开锁脉宽匹配容差 (us)，默认 ±30')
    p.add_argument('--record-s', type=float, default=3.0, help='触发后完整录制分析窗口 (s)，默认 3.0s（需覆盖掉落+落体总时间）')
    p.add_argument('--min-detect-s', type=float, default=0.45, help='忽略开锁后前多少秒的鼠标/舵机启动声（默认 0.45s）')
    p.add_argument('--abs-floor', type=int, default=1200, help='主撞击幅值绝对下限 (0..32767)，默认 1200')
    p.add_argument('--major-frac', type=float, default=0.45, help='主撞击判定占全窗最大峰值的比例，默认 0.45')
    p.add_argument('--mic-dist-m', type=float, default=0.5, help='麦克风到落点近似距离 (m)')
    p.add_argument('--host', default='192.168.1.7', help='A 机 SSH 地址')
    p.add_argument('--user', default='nvidia', help='A 机用户名')
    p.add_argument('--key', default=str(Path.home() / '.ssh' / 'id_ed25519'), help='SSH 私钥路径')
    p.add_argument('--alias', default='192.168.155.186', help='A 机 SSH HostKeyAlias')
    p.add_argument('--bind-ip', default='', help='可选：显式绑定本机 WLAN IP')
    p.add_argument('--out-csv', type=Path, default=ROOT / 'report' / 'calib_servo_raw.csv', help='原始样本 CSV 路径')
    p.add_argument('--out-json', type=Path, default=ROOT / 'report' / 'calib_servo.json', help='最终统计 JSON 路径')
    p.add_argument('--out-fig', type=Path, default=ROOT / 'report' / 'paper_figures' / 'fig_real_servo_latency', help='最终矢量图前缀')
    return p


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    if args.test_mic:
        return run_mic_test(abs_floor=args.abs_floor)

    height_cm = args.height_cm
    if height_cm is None:
        height_cm = float(input('请输入载荷底面到下方硬面的垂直高度 H (单位 cm，例如 85.9): ').strip())
    if height_cm <= 1.0 or height_cm > 300.0:
        print('❌ 高度 H 超出合理范围 (1..300 cm)', file=sys.stderr)
        return 2
    height_m = height_cm / 100.0
    t_fall_preview = math.sqrt(2.0 * height_m / GRAVITY_MPS2)
    min_detect_s = max(float(args.min_detect_s), t_fall_preview + 0.05)

    rtt_s = measure_ssh_rtt(args.host)
    existing = load_existing_rows(args.out_csv)
    next_trial = (max(int(r['trial']) for r in existing) + 1) if existing else 1
    valid_count = sum(1 for r in existing if str(r.get('valid', '1')).strip() not in ('0', 'false'))
    mass_g = float(args.mass_g)

    print('=' * 74)
    print('🔧 A 机 360° 舵机定高落地声学脱扣延迟标定 v2（后台连续收音 · 全窗主峰防误触）')
    print(f'   高度 H = {height_cm:.1f} cm → 自由落体 t_fall = {t_fall_preview*1000:.1f} ms')
    print(f'   每轮录制窗口 = {args.record_s:.1f} s | 屏蔽前 {min_detect_s:.2f} s（自动避开鼠标声/早于自由落体的伪脉冲）')
    print(f'   Wi-Fi RTT ≈ {rtt_s*1000:.1f} ms | 监听开锁脉宽 = {args.open_us}±{args.tol_us} us')
    print(f'   已有样本 = {valid_count} 条 | 目标 = {args.target_trials} 条 | CSV = {args.out_csv}')
    print('=' * 74)

    print('📡 正在连接 A 机只读 PWM 监听器...')
    watcher = RemotePwmWatcher(
        host=args.host, user=args.user, key=args.key, alias=args.alias,
        open_us=args.open_us, tol_us=args.tol_us, bind_ip=args.bind_ip,
    )
    print('✅ 就绪！请保持桌面 jetson_pwm33_console.pyw 打开。')
    print('   提示：输入 [m 191] / [m 282] 切质量，[r 2.5] 改录制秒数，[q] 结束并生成论文图表。\n')

    record_s = float(args.record_s)
    try:
        with ContinuousWinMic(keep_s=max(6.0, record_s + 2.0)) as mic:
            while True:
                print(f'--- 准备第 {next_trial} 次（当前有效 {valid_count}/{args.target_trials}，质量 {mass_g:.0f} g）---')
                cmd_in = input('挂好载荷并对齐闭合基准后，按 [Enter] 开始监听（或 m <质量> / h <高度cm> / q 结束）: ').strip()
                if cmd_in.lower() == 'q':
                    break
                if cmd_in.lower().startswith('m '):
                    mass_g = float(cmd_in.split()[1])
                    print(f'  ↪ 已切换载荷质量为 {mass_g:.0f} g')
                    continue
                if cmd_in.lower().startswith('h '):
                    height_cm = float(cmd_in.split()[1])
                    height_m = height_cm / 100.0
                    t_fall_preview = math.sqrt(2.0 * height_m / GRAVITY_MPS2)
                    min_detect_s = max(float(args.min_detect_s), t_fall_preview + 0.05)
                    print(f'  ↪ 已更新高度 H = {height_cm:.1f} cm (t_fall = {t_fall_preview*1000:.1f} ms)')
                    continue

                watcher.drain()
                print(f'  ⏳ 等待你在桌面控制台点击 {args.open_us} us（应用脉宽）...')
                t_cmd_rx, raw_evt = watcher.wait_for_open()
                print(f'  🚀 捕获开锁指令 ({raw_evt})！请等待 {record_s:.1f} s 录完载荷落地声（落地后再点停止）...')

                t_end_wait = t_cmd_rx + record_s
                while time.perf_counter() < t_end_wait:
                    time.sleep(0.02)

                chunks = mic.snapshot_since(t_cmd_rx)
                det, bins_100ms = analyze_impact_window(
                    chunks,
                    sample_rate=mic.sample_rate,
                    t_cmd_rx=t_cmd_rx,
                    min_detect_s=min_detect_s,
                    abs_floor=args.abs_floor,
                    major_frac=args.major_frac,
                )
                if det is None:
                    print('  ' + format_envelope_bar(bins_100ms, None))
                    print(f'  ⚠️  {record_s:.1f}s 窗口内未检测到清晰落地撞击声（峰值过小或落地晚于 {record_s:.1f}s），本次未保存。\n')
                    continue

                t_hit, snr, base_pk, max_pk = det
                tau_s, t_fall, t_sound = compute_acoustic_latency(
                    t_cmd_rx_s=t_cmd_rx,
                    t_hit_s=t_hit,
                    height_m=height_m,
                    ssh_rtt_s=rtt_s,
                    mic_dist_m=args.mic_dist_m,
                )
                total_dt = t_hit - t_cmd_rx
                print('  ' + format_envelope_bar(bins_100ms, total_dt))
                print(
                    f'  ✅ 检出主撞击！总耗时={total_dt:.3f}s - 落体={t_fall:.3f}s '
                    f'⇒ 脱扣延迟 τ_servo = 【{tau_s:.3f} s】 '
                    f'(主峰={max_pk}, 本底={base_pk:.0f}, SNR={snr:.1f}x)'
                )
                keep = input('  确认保存？[Enter] 保存 | [r] 丢弃重测本次: ').strip().lower()
                if keep == 'r':
                    print('  🗑️  已丢弃本次，准备重测。\n')
                    continue

                now_wall = time.time()
                append_row(args.out_csv, {
                    'trial': next_trial,
                    't_cmd_s': f'{now_wall - total_dt:.6f}',
                    't_detach_s': f'{now_wall - total_dt + tau_s:.6f}',
                    'latency_s': f'{tau_s:.6f}',
                    'mass_g': f'{mass_g:.1f}',
                    'valid': '1' if tau_s > 0.0 else '0',
                    'note': f'acoustic_v2_H{height_cm:.1f}cm_snr{snr:.1f}x',
                })
                next_trial += 1
                if tau_s > 0.0:
                    valid_count += 1
                print(f'  💾 已保存到 {args.out_csv}（累计有效 {valid_count}/{args.target_trials}）\n')
    except KeyboardInterrupt:
        print('\n收到 Ctrl+C，结束采数。')
    finally:
        watcher.close()

    if valid_count > 0:
        return run_finalize(args.out_csv, args.out_json, args.out_fig)
    print('未保存有效样本，退出。')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
