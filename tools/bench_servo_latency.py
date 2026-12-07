#!/usr/bin/env python3
"""bench_servo_latency.py —— A 机 180° 位置舵机机械爪脱扣延迟台架标定工具（零 ROS 依赖）。

对应论文实验一 ①（docs/PAPER_SPEC.md §2.1 & §3.2）与 PROGRESS_PLAN.md S2：
- 统计 ≥30 次从舵机 PWM 命令时间戳到爪内微动/光电开关硬中断脱扣时间戳的延迟分布：
  均值 τ̄_servo、标准差 σ_{τ,servo}、99% 上界 P99 与抖动上界 Δτ_servo；
- 校验是否满足论文目标（τ̄_servo < 0.10 s, n_valid ≥ 30），输出可直接填入
  `config/payload_servo.yaml` 的标定建议，并导出 JSON 与期刊级矢量图（PNG + PDF）。

安全红线：
- 本工具默认**严禁输出任何真实舵机 PWM 信号**，仅做离线统计、--mock 自测或
  在用户显式传入 `--live-listen --allow-hardware` 时被动监听 GPIO 边沿中断时间戳。
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
import time
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

DEFAULT_SPEEDS_MPS = (0.6, 0.8, 1.0, 1.2)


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


@dataclass(frozen=True)
class ServoSample:
    """单次机械爪脱扣台架试验时间戳样本。"""
    trial: int
    t_cmd_s: float
    t_detach_s: float
    mass_g: float = 200.0
    valid: bool = True
    note: str = ''

    @property
    def latency_s(self) -> float:
        return float(self.t_detach_s) - float(self.t_cmd_s)


def generate_mock_servo_samples(
    trials: int = 40,
    seed: int = 2026,
    mean_s: float = 0.058,
    std_s: float = 0.0085,
    masses_g: Sequence[float] = (100.0, 200.0, 300.0),
) -> List[ServoSample]:
    """生成物理逼真的 180° 高速金属齿位置舵机脱扣延迟离线仿真样本（不接触硬件）。"""
    rng = np.random.default_rng(int(seed))
    n = max(1, int(trials))
    # 使用轻微右偏的截断正态 + Gamma 机械微摩擦尾滞模拟真实 180° 舵机
    base_t = 1700000000.0
    samples: List[ServoSample] = []
    for idx in range(n):
        mass_g = float(masses_g[idx % len(masses_g)])
        # 重载对机械爪轻扣有极轻微静摩擦偏移（约 +2 ms / 100g）
        mass_offset = 0.002 * ((mass_g - 200.0) / 100.0)
        # 主体高斯 + 极小右偏尾滞
        raw_dt = float(rng.normal(mean_s + mass_offset, std_s * 0.85) + rng.exponential(std_s * 0.25))
        dt = max(0.025, min(0.180, raw_dt))
        t_cmd = base_t + idx * 3.0
        samples.append(ServoSample(
            trial=idx + 1,
            t_cmd_s=t_cmd,
            t_detach_s=t_cmd + dt,
            mass_g=mass_g,
            valid=True,
            note='mock_180deg_position_servo',
        ))
    return samples


def save_servo_csv(path: Path, samples: Sequence[ServoSample]) -> None:
    """保存原始时间戳 CSV 便于复查与论文归档。"""
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('w', encoding='utf-8', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['trial', 't_cmd_s', 't_detach_s', 'latency_s', 'mass_g', 'valid', 'note'])
        for s in samples:
            writer.writerow([
                s.trial,
                f'{s.t_cmd_s:.6f}',
                f'{s.t_detach_s:.6f}',
                f'{s.latency_s:.6f}',
                f'{s.mass_g:.1f}',
                '1' if s.valid else '0',
                s.note,
            ])


def load_servo_csv(path: Path) -> List[ServoSample]:
    """从 CSV 加载台架实测样本（兼容带/不带 mass_g, valid, note 列）。"""
    samples: List[ServoSample] = []
    with path.open('r', encoding='utf-8', newline='') as f:
        reader = csv.DictReader(f)
        for row_idx, row in enumerate(reader, start=1):
            trial = int(row.get('trial') or row_idx)
            if row.get('t_cmd_s') not in (None, '') and row.get('t_detach_s') not in (None, ''):
                t_cmd = float(row['t_cmd_s'])
                t_detach = float(row['t_detach_s'])
            elif row.get('latency_s') not in (None, ''):
                t_cmd = float(row_idx)
                t_detach = t_cmd + float(row['latency_s'])
            else:
                raise ValueError(f'CSV 第 {row_idx} 行缺少 t_cmd_s/t_detach_s 或 latency_s 字段')
            mass_g = float(row['mass_g']) if row.get('mass_g') not in (None, '') else 200.0
            valid_raw = str(row.get('valid', '1')).strip().lower()
            valid = valid_raw not in ('0', 'false', 'no', 'n')
            note = str(row.get('note', '')).strip()
            samples.append(ServoSample(
                trial=trial,
                t_cmd_s=t_cmd,
                t_detach_s=t_detach,
                mass_g=mass_g,
                valid=valid,
                note=note,
            ))
    return samples


def compute_servo_stats(
    samples: Sequence[ServoSample],
    target_mean_s: float = 0.10,
    min_trials: int = 30,
    max_valid_latency_s: float = 1.0,
    speeds_mps: Sequence[float] = DEFAULT_SPEEDS_MPS,
    servo_mode: str = 'sensor',
) -> Dict[str, Any]:
    """统计机械爪脱扣延迟分布并输出论文参数与 payload_servo.yaml 建议。"""
    valid_latencies: List[float] = []
    valid_by_mass: Dict[str, List[float]] = {}
    invalid_records: List[Dict[str, Any]] = []

    for s in samples:
        dt = s.latency_s
        if not s.valid:
            invalid_records.append({'trial': s.trial, 'reason': s.note or 'marked_invalid'})
            continue
        if not math.isfinite(dt) or dt <= 0.0:
            invalid_records.append({'trial': s.trial, 'reason': f'non_positive_latency:{dt:.6f}'})
            continue
        if dt > max_valid_latency_s:
            invalid_records.append({'trial': s.trial, 'reason': f'timeout_or_snag:{dt:.6f}s'})
            continue
        valid_latencies.append(dt)
        m_key = f'{int(round(s.mass_g))}g'
        valid_by_mass.setdefault(m_key, []).append(dt)

    if not valid_latencies:
        raise ValueError('无有效脱扣延迟样本，无法计算统计量')

    arr = np.asarray(valid_latencies, dtype=float)
    mean_s = float(np.mean(arr))
    std_s = float(np.std(arr, ddof=1)) if arr.size > 1 else 0.0
    median_s = float(np.median(arr))
    min_s = float(np.min(arr))
    max_s = float(np.max(arr))
    p95_s = float(np.percentile(arr, 95))
    p99_s = float(np.percentile(arr, 99))
    jitter_bound_s = float(max(p99_s - mean_s, 3.0 * std_s))

    by_mass_stats: Dict[str, Dict[str, float]] = {}
    for k, vals in sorted(valid_by_mass.items(), key=lambda kv: float(kv[0][:-1])):
        a = np.asarray(vals, dtype=float)
        by_mass_stats[k] = {
            'n': int(a.size),
            'mean_s': float(np.mean(a)),
            'std_s': float(np.std(a, ddof=1)) if a.size > 1 else 0.0,
            'p99_s': float(np.percentile(a, 99)),
        }

    sigma_servo_by_va = {
        f'{float(v):.1f}m/s': round(abs(float(v)) * std_s, 5)
        for v in speeds_mps
    }

    # 按 payload_catch/payload_servo.py ServoConfig 约束给出安全建议值
    if servo_mode == 'timed_360':
        recommended_tolerance_s = round(max(0.02, jitter_bound_s), 4)
        recommended_feedback_timeout_s = 0.15
        recommended_max_output_s = round(max(mean_s + 0.5, p99_s + 0.4), 3)
        recommended_yaml = {
            'confirmation_mode': 'timed',
            'delay_reference': 'bench_acoustic_direct',
            'release_delay_s': round(mean_s, 4),
            'delay_tolerance_s': recommended_tolerance_s,
            'feedback_timeout_s': recommended_feedback_timeout_s,
            'max_output_s': recommended_max_output_s,
        }
        meets_target = (len(valid_latencies) >= int(min_trials)) and (std_s <= 0.15)
    else:
        recommended_tolerance_s = round(min(0.02, max(0.005, std_s * 1.5)), 4)
        recommended_feedback_timeout_s = round(min(0.20, max(0.05, p99_s + 0.05)), 3)
        recommended_max_output_s = round(max(mean_s + recommended_tolerance_s + 0.15, p99_s + 0.25), 3)
        recommended_yaml = {
            'confirmation_mode': 'sensor',
            'delay_reference': 'local_command_direct',
            'release_delay_s': round(mean_s, 4),
            'delay_tolerance_s': recommended_tolerance_s,
            'feedback_timeout_s': recommended_feedback_timeout_s,
            'max_output_s': recommended_max_output_s,
        }
        meets_target = (len(valid_latencies) >= int(min_trials)) and (mean_s < float(target_mean_s))
    return {
        'generated_at_utc': datetime.now(timezone.utc).isoformat(),
        'servo_mode': servo_mode,
        'n_total': len(samples),
        'n_valid': len(valid_latencies),
        'n_invalid': len(invalid_records),
        'invalid_records': invalid_records,
        'mean_s': mean_s,
        'std_s': std_s,
        'median_s': median_s,
        'min_s': min_s,
        'max_s': max_s,
        'p95_s': p95_s,
        'p99_s': p99_s,
        'jitter_bound_s': jitter_bound_s,
        'target_mean_s': float(target_mean_s),
        'max_valid_latency_s': float(max_valid_latency_s),
        'min_trials_required': int(min_trials),
        'meets_paper_target': bool(meets_target),
        'by_mass': by_mass_stats,
        'sigma_servo_m_by_va': sigma_servo_by_va,
        'recommended_servo_yaml': recommended_yaml,
        'latencies_s': [round(x, 6) for x in valid_latencies],
    }


def plot_servo_latency(
    stats: Dict[str, Any],
    samples: Sequence[ServoSample],
    out_stem: Path,
    is_mock: bool = False,
) -> List[Path]:
    """绘制期刊级舵机脱扣延迟双联图（直方图 + 试验序列稳定性）。"""
    setup_pub_style()
    max_valid_s = float(stats.get('max_valid_latency_s', 1.0))
    servo_mode = str(stats.get('servo_mode', 'sensor'))
    valid_samples = [
        s for s in samples
        if s.valid and math.isfinite(s.latency_s) and 0.0 < s.latency_s <= max_valid_s
    ]
    use_sec = (servo_mode == 'timed_360') or (float(stats['mean_s']) >= 0.5)
    scale = 1.0 if use_sec else 1000.0
    unit = 's' if use_sec else 'ms'
    fmt = '.3f' if use_sec else '.1f'

    lat_val = np.asarray([s.latency_s * scale for s in valid_samples], dtype=float)
    mean_v = stats['mean_s'] * scale
    std_v = stats['std_s'] * scale
    p99_v = stats['p99_s'] * scale
    target_v = stats['target_mean_s'] * scale

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(9.2, 3.6))

    # (a) 脱扣延迟直方图 + 高斯拟合
    bins = max(8, min(20, int(round(math.sqrt(lat_val.size) * 2.0))))
    ax1.hist(lat_val, bins=bins, density=True, color='#0072B2', alpha=0.68,
             edgecolor='white', linewidth=0.8, label=f'Empirical (N={lat_val.size})')
    if std_v > 1e-6:
        hi_x = lat_val.max() + 2.5 * std_v
        if not use_sec:
            hi_x = max(hi_x, target_v + 5.0)
        xs = np.linspace(max(0.0, lat_val.min() - 2.5 * std_v), hi_x, 200)
        pdf = (1.0 / (std_v * math.sqrt(2.0 * math.pi))) * np.exp(-0.5 * ((xs - mean_v) / std_v) ** 2)
        ax1.plot(xs, pdf, color='#003F5C', linewidth=1.8, label=r'Gaussian fit')
    ax1.axvline(mean_v, color='#009E73', linestyle='-', linewidth=1.8,
                label=rf'Mean $\bar{{\tau}}_{{\mathrm{{servo}}}} = {mean_v:{fmt}}$ {unit}')
    ax1.axvline(p99_v, color='#D55E00', linestyle='--', linewidth=1.6,
                label=rf'$P_{{99}} = {p99_v:{fmt}}$ {unit}')
    if not use_sec:
        ax1.axvline(target_v, color='#CC0000', linestyle=':', linewidth=1.5,
                    label=rf'Target $< {target_v:.0f}$ ms')
    ax1.set_xlabel(rf'Mechanical Release Latency $\tau_{{\mathrm{{servo}}}}$ ({unit})')
    ax1.set_ylabel(f'Probability Density (1/{unit})')
    ax1.set_title('(a) 360° Servo Release Latency Distribution' if servo_mode == 'timed_360'
                  else '(a) Servo-to-Microswitch Latency Distribution')
    ax1.grid(True, alpha=0.65)
    y_top = ax1.get_ylim()[1]
    ax1.set_ylim(0.0, y_top * 1.24)
    ax1.legend(loc='upper left' if use_sec else 'upper right', fontsize=7.6)

    # (b) 试验序列趋势（按质量着色）
    default_colors = ['#0072B2', '#009E73', '#D55E00', '#CC79A7', '#E69F00', '#56B4E9']
    masses_seen = sorted({int(round(s.mass_g)) for s in valid_samples})
    for idx_m, m_int in enumerate(masses_seen):
        pts = [(s.trial, s.latency_s * scale) for s in valid_samples if int(round(s.mass_g)) == m_int]
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        ax2.scatter(xs, ys, s=30, color=default_colors[idx_m % len(default_colors)],
                    alpha=0.88, edgecolor='white', linewidth=0.5, label=f'{m_int} g')
    t_min = min(s.trial for s in valid_samples)
    t_max = max(s.trial for s in valid_samples)
    ax2.axhline(mean_v, color='#333333', linestyle='-', linewidth=1.3, label='Mean')
    ax2.fill_between([t_min - 0.5, t_max + 0.5], mean_v - 2.0 * std_v, mean_v + 2.0 * std_v,
                     color='#0072B2', alpha=0.14, label=r'$\pm 2\sigma_{\tau}$ band')
    ax2.set_xlim(t_min - 0.8, t_max + 0.8)
    y_lo = min(float(lat_val.min()), mean_v - 2.0 * std_v)
    y_hi = max(float(lat_val.max()), mean_v + 2.0 * std_v)
    y_span = max(0.05 if use_sec else 8.0, y_hi - y_lo)
    ax2.set_ylim(y_lo - 0.10 * y_span, y_hi + 0.34 * y_span)
    ax2.set_xlabel('Bench Trial Index')
    ax2.set_ylabel(rf'Release Latency $\tau_{{\mathrm{{servo}}}}$ ({unit})')
    ax2.set_title('(b) Repeatability Across Trials & Payload Mass')
    ax2.grid(True, alpha=0.65)
    ax2.legend(loc='upper right', ncol=2, fontsize=7.5)

    if is_mock:
        fig.suptitle('Servo Latch Latency Calibration [MOCK SELF-TEST PREVIEW]', fontsize=10.5, color='#666666', y=1.02)
    fig.tight_layout()
    out_stem.parent.mkdir(parents=True, exist_ok=True)
    png_path = out_stem.with_suffix('.png')
    pdf_path = out_stem.with_suffix('.pdf')
    fig.savefig(png_path, dpi=300, bbox_inches='tight', pad_inches=0.06)
    fig.savefig(pdf_path, bbox_inches='tight', pad_inches=0.06)
    plt.close(fig)
    return [png_path, pdf_path]


def run_live_passive_listen(
    gpio_pin: int,
    trials: int,
    mass_g: float,
    gpio_edge: str = 'falling',
    timeout_s: float = 5.0,
) -> List[ServoSample]:
    """被动监听 GPIO 微动开关中断与操作员/命令触发时间戳（绝不输出真实 PWM）。

    典型台架用法：由用户单独授权运行的舵机命令端发出单次开爪指令并同步回车或触发标记，
    本进程仅只读监听 Jetson.GPIO / gpiod 微动开关硬中断精确锁定离爪时间戳 t_detach。
    """
    try:
        import Jetson.GPIO as GPIO  # type: ignore[import-not-found]
    except ImportError as exc:
        raise RuntimeError(
            '被动硬件监听需要运行在已安装 Jetson.GPIO 的机载 Linux 环境中；'
            '离线分析请改用 --input-csv <path> 或 --mock。'
        ) from exc

    edge_map = {'falling': GPIO.FALLING, 'rising': GPIO.RISING, 'both': GPIO.BOTH}
    edge_const = edge_map[gpio_edge.lower()]
    GPIO.setmode(GPIO.BOARD)
    GPIO.setup(gpio_pin, GPIO.IN, pull_up_down=GPIO.PUD_UP)

    samples: List[ServoSample] = []
    print(f'[SAFETY] 被动只读监听模式启动（绝不输出 PWM），BOARD pin={gpio_pin}, edge={gpio_edge}, 目标 {trials} 次')
    try:
        for idx in range(1, trials + 1):
            input(f'[{idx}/{trials}] 挂好 {mass_g:.0f}g 圆柱后，在发出开爪命令瞬间按 Enter 记录 t_cmd (Ctrl+C 结束)... ')
            t_cmd = time.time()
            channel = GPIO.wait_for_edge(gpio_pin, edge_const, timeout=int(timeout_s * 1000))
            t_detach = time.time()
            if channel is None:
                print(f'  ⚠️  第 {idx} 次等待微动开关中断超时（>{timeout_s:.1f}s），标记为无效样本')
                samples.append(ServoSample(idx, t_cmd, t_detach, mass_g=mass_g, valid=False, note='gpio_timeout'))
            else:
                dt_ms = (t_detach - t_cmd) * 1000.0
                print(f'  ✅ 第 {idx} 次捕获脱扣中断：τ = {dt_ms:.2f} ms')
                samples.append(ServoSample(idx, t_cmd, t_detach, mass_g=mass_g, valid=True, note='gpio_edge'))
    except KeyboardInterrupt:
        print('\n收到中断，保存已采集样本。')
    finally:
        GPIO.cleanup(gpio_pin)
    return samples


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description='A 机 180° 位置舵机机械爪脱扣延迟台架标定脚本（默认禁止任何真实 PWM 输出）',
    )
    mode = p.add_mutually_exclusive_group(required=True)
    mode.add_argument('--mock', action='store_true', help='离线自测模式：生成模拟样本、校验统计并出预览图')
    mode.add_argument('--input-csv', type=Path, help='离线解析现场采集的原始时间戳 CSV')
    mode.add_argument('--live-listen', action='store_true', help='被动监听 GPIO 微动开关中断（须配 --allow-hardware）')

    p.add_argument('--allow-hardware', action='store_true', help='显式确认允许以只读模式打开 GPIO 中断（仍绝不发 PWM）')
    p.add_argument('--gpio-pin', type=int, default=31, help='Jetson BOARD 物理引脚号（默认 31）')
    p.add_argument('--gpio-edge', choices=('falling', 'rising', 'both'), default='falling', help='微动开关触发边沿')
    p.add_argument('--mass-g', type=float, default=200.0, help='现场采集时的载荷质量 (g)')
    p.add_argument('--trials', type=int, default=40, help='--mock 或 --live-listen 试验次数（论文要求 ≥30）')
    p.add_argument('--seed', type=int, default=2026, help='--mock 随机种子')
    p.add_argument('--target-mean-s', type=float, default=0.10, help='论文舵机平均延迟目标上界 (s)')
    p.add_argument('--max-valid-s', type=float, default=None, help='有效样本上限 (s)；sensor 默认 1.0，timed_360 默认 5.0')
    p.add_argument('--servo-mode', choices=('sensor', 'timed_360'), default='sensor',
                   help='舵机类型：sensor (180°位置舵机+开关) 或 timed_360 (实机360°连续舵机)')
    p.add_argument('--out-json', type=Path, default=None, help='统计 JSON 输出路径')
    p.add_argument('--out-csv', type=Path, default=None, help='原始样本 CSV 保存路径')
    p.add_argument('--out-fig', type=Path, default=None, help='矢量图输出路径前缀（自动生成 .png 与 .pdf）')
    p.add_argument('--no-plot', action='store_true', help='跳过绘图仅输出 JSON')
    return p


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = build_arg_parser().parse_args(argv)

    if args.live_listen and not args.allow_hardware:
        print('❌ 安全门禁拦截：--live-listen 必须显式传入 --allow-hardware 确认被动监听 GPIO。', file=sys.stderr)
        return 2

    is_mock = bool(args.mock)
    if is_mock:
        samples = generate_mock_servo_samples(trials=args.trials, seed=args.seed)
        default_json = ROOT / 'report' / 'bench_mock' / 'calib_servo_mock.json'
        default_fig = ROOT / 'report' / 'bench_mock' / 'fig_bench_servo_mock'
        default_csv = ROOT / 'report' / 'bench_mock' / 'calib_servo_mock.csv'
    elif args.input_csv is not None:
        samples = load_servo_csv(args.input_csv)
        default_json = ROOT / 'report' / 'calib_servo.json'
        default_fig = ROOT / 'report' / 'paper_figures' / 'fig_real_servo_latency'
        default_csv = None
    else:
        samples = run_live_passive_listen(
            gpio_pin=args.gpio_pin,
            trials=args.trials,
            mass_g=args.mass_g,
            gpio_edge=args.gpio_edge,
        )
        default_json = ROOT / 'report' / 'calib_servo.json'
        default_fig = ROOT / 'report' / 'paper_figures' / 'fig_real_servo_latency'
        default_csv = ROOT / 'report' / 'calib_servo_raw.csv'

    out_json = args.out_json or default_json
    out_fig = args.out_fig or default_fig
    out_csv = args.out_csv or default_csv

    if out_csv is not None:
        save_servo_csv(out_csv, samples)

    max_valid_s = args.max_valid_s if args.max_valid_s is not None else (5.0 if args.servo_mode == 'timed_360' else 1.0)
    stats = compute_servo_stats(
        samples,
        target_mean_s=args.target_mean_s,
        max_valid_latency_s=max_valid_s,
        servo_mode=args.servo_mode,
    )
    stats['mode'] = 'mock' if is_mock else ('csv' if args.input_csv is not None else 'live_passive_gpio')
    out_json.parent.mkdir(parents=True, exist_ok=True)
    out_json.write_text(json.dumps(stats, indent=2, ensure_ascii=False) + '\n', encoding='utf-8')

    figs: List[Path] = []
    if not args.no_plot:
        figs = plot_servo_latency(stats, samples, out_fig, is_mock=is_mock)

    print(
        f'✅ 舵机脱扣延迟标定完成 ({stats["mode"]}): '
        f'valid={stats["n_valid"]}/{stats["n_total"]}, '
        f'mean={stats["mean_s"]*1000:.2f}ms, std={stats["std_s"]*1000:.2f}ms, '
        f'P99={stats["p99_s"]*1000:.2f}ms, meets_target={stats["meets_paper_target"]}'
    )
    print(f'   JSON → {out_json}')
    if figs:
        print(f'   FIG  → {figs[0]} & {figs[1]}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
