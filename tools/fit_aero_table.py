#!/usr/bin/env python3
"""fit_aero_table.py —— 下洗流均值-方差正交分解标定拟合脚本（零 ROS 依赖）。

对应论文实验一 ③（docs/PAPER_SPEC.md §3.1）与 PROGRESS_PLAN.md S2：
- 读取动捕离线 CSV 落点记录，严格执行下洗流统计正交分解：
    Δp_aero = μ_aero(m_hat, v_A) + η_aero = -c_μ(m_hat) * v_A_xy + b_0 + η_aero
    η_aero ~ N(0, σ_aero(m_hat)² I₂)
- 通过联合线性最小二乘同步辨识各质量档位的确定性均值飘移系数 c_μ(m_hat) 与全局静态偏置 b_0，
  计算去偏后的零均值随机散布标准差 σ_aero(m_hat)（及可选 B 机跟飞标准差 σ_track(m_hat)）；
- 直接导出可被 `payload_catch.coord_cert.AeroCalibrationTable.from_file()` 加载的 JSON / YAML
  标定文件，并自动回读核验与绘制论文期刊级矢量图（PNG + PDF）。
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from dataclasses import dataclass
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

from payload_catch import coord_cert as cc  # noqa: E402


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
class DropSample:
    """单次动捕离线落点标定样本（NED XY 平面）。"""
    mass_kg: float
    vx_mps: float
    vy_mps: float
    dx_m: float
    dy_m: float
    track_err_x_m: Optional[float] = None
    track_err_y_m: Optional[float] = None

    @property
    def speed_mps(self) -> float:
        return math.hypot(self.vx_mps, self.vy_mps)


def generate_mock_drop_samples(
    masses_kg: Sequence[float] = (0.10, 0.20, 0.30),
    speeds_mps: Sequence[float] = (0.0, 0.6, 1.0, 1.2),
    reps_per_cell: int = 12,
    seed: int = 2026,
    true_table: Optional[cc.AeroCalibrationTable] = None,
) -> List[DropSample]:
    """生成逼真的动捕离线落点网格数据（含各质量均值飘移、轻微空调静偏与随机散布）。"""
    rng = np.random.default_rng(int(seed))
    tbl = true_table or cc.AeroCalibrationTable(static_bias_xy=(0.006, -0.004))
    samples: List[DropSample] = []
    for m in masses_kg:
        sig_a = tbl.sigma_aero(m)
        sig_t = tbl.sigma_track(m)
        for v_mag in speeds_mps:
            for r in range(int(reps_per_cell)):
                # 交替沿不同航向（前飞为主、带少量斜飞）以充分激励二维平面
                theta = 0.0 if (r % 3 != 2) else float(rng.uniform(-0.6, 0.6))
                vx = float(v_mag * math.cos(theta))
                vy = float(v_mag * math.sin(theta))
                mu = tbl.mean_drift_xy(m, (vx, vy))
                noise = rng.normal(0.0, sig_a, size=2)
                trk_err = rng.normal(0.0, sig_t, size=2)
                samples.append(DropSample(
                    mass_kg=round(float(m), 3),
                    vx_mps=vx,
                    vy_mps=vy,
                    dx_m=float(mu[0] + noise[0]),
                    dy_m=float(mu[1] + noise[1]),
                    track_err_x_m=float(trk_err[0]),
                    track_err_y_m=float(trk_err[1]),
                ))
    return samples


def save_drop_csv(path: Path, samples: Sequence[DropSample]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('w', encoding='utf-8', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['mass_kg', 'vx_mps', 'vy_mps', 'dx_m', 'dy_m', 'track_err_x_m', 'track_err_y_m'])
        for s in samples:
            writer.writerow([
                f'{s.mass_kg:.3f}',
                f'{s.vx_mps:.4f}',
                f'{s.vy_mps:.4f}',
                f'{s.dx_m:.6f}',
                f'{s.dy_m:.6f}',
                '' if s.track_err_x_m is None else f'{s.track_err_x_m:.6f}',
                '' if s.track_err_y_m is None else f'{s.track_err_y_m:.6f}',
            ])


def load_drop_csv(path: Path) -> List[DropSample]:
    """读取动捕离线落点 CSV。

    兼容两种常见格式：
    - 格式 A：直接提供 `dx_m, dy_m`（实测落点减去纯弹道落点）；
    - 格式 B：提供 `p_gt_x, p_gt_y, p_ballistic_x, p_ballistic_y`，自动作差。
    质量列兼容 `mass_kg` 或 `mass_g`。
    """
    samples: List[DropSample] = []
    with path.open('r', encoding='utf-8', newline='') as f:
        reader = csv.DictReader(f)
        for idx, row in enumerate(reader, start=1):
            if row.get('mass_kg') not in (None, ''):
                mass_kg = float(row['mass_kg'])
            elif row.get('mass_g') not in (None, ''):
                mass_kg = float(row['mass_g']) / 1000.0
            else:
                raise ValueError(f'CSV 第 {idx} 行缺少 mass_kg 或 mass_g')

            vx = float(row['vx_mps'])
            vy = float(row.get('vy_mps') or 0.0)

            if row.get('dx_m') not in (None, '') and row.get('dy_m') not in (None, ''):
                dx = float(row['dx_m'])
                dy = float(row['dy_m'])
            elif all(row.get(k) not in (None, '') for k in ('p_gt_x', 'p_gt_y', 'p_ballistic_x', 'p_ballistic_y')):
                dx = float(row['p_gt_x']) - float(row['p_ballistic_x'])
                dy = float(row['p_gt_y']) - float(row['p_ballistic_y'])
            else:
                raise ValueError(f'CSV 第 {idx} 行缺少 dx_m/dy_m 或 p_gt/p_ballistic 坐标列')

            tx = float(row['track_err_x_m']) if row.get('track_err_x_m') not in (None, '') else None
            ty = float(row['track_err_y_m']) if row.get('track_err_y_m') not in (None, '') else None
            samples.append(DropSample(
                mass_kg=round(mass_kg, 3),
                vx_mps=vx,
                vy_mps=vy,
                dx_m=dx,
                dy_m=dy,
                track_err_x_m=tx,
                track_err_y_m=ty,
            ))
    if not samples:
        raise ValueError(f'CSV 文件无数据行: {path}')
    return samples


def fit_aero_calibration(
    samples: Sequence[DropSample],
    default_track_table: Optional[Dict[float, float]] = None,
) -> Tuple[cc.AeroCalibrationTable, Dict[str, Any]]:
    """执行联合最小二乘正交分解，拟合 AeroCalibrationTable 与诊断统计。

    线性模型：
      dx_i = -c_μ(m_i) * vx_i + b_x + η_{ix}
      dy_i = -c_μ(m_i) * vy_i + b_y + η_{iy}
    """
    if not samples:
        raise ValueError('无落点样本可供拟合')

    masses = sorted({round(float(s.mass_kg), 3) for s in samples})
    m_to_col = {m: i for i, m in enumerate(masses)}
    n_masses = len(masses)
    n_rows = 2 * len(samples)

    # 参数向量 θ = [c_μ(m_0), ..., c_μ(m_{M-1}), b_x, b_y]
    A = np.zeros((n_rows, n_masses + 2), dtype=float)
    y = np.zeros(n_rows, dtype=float)
    for idx, s in enumerate(samples):
        col = m_to_col[round(float(s.mass_kg), 3)]
        A[2 * idx, col] = -s.vx_mps
        A[2 * idx, n_masses] = 1.0
        y[2 * idx] = s.dx_m

        A[2 * idx + 1, col] = -s.vy_mps
        A[2 * idx + 1, n_masses + 1] = 1.0
        y[2 * idx + 1] = s.dy_m

    theta, _, _, _ = np.linalg.lstsq(A, y, rcond=None)
    mean_coeff_by_mass: Dict[float, float] = {}
    for m, col in m_to_col.items():
        # 气动顺/逆风系数允许小幅非负或按实际实测，保留真实符号
        mean_coeff_by_mass[m] = round(float(theta[col]), 6)
    bias_xy = (round(float(theta[n_masses]), 6), round(float(theta[n_masses + 1]), 6))

    # 按质量分组计算去偏后残差方差 σ_aero 与可选 σ_track
    fallback_track = default_track_table or cc.AeroCalibrationTable().track_by_mass
    sigma_by_mass: Dict[float, float] = {}
    track_by_mass: Dict[float, float] = {}
    per_mass_report: Dict[str, Dict[str, Any]] = {}

    for m in masses:
        grp = [s for s in samples if round(float(s.mass_kg), 3) == m]
        c_mu = mean_coeff_by_mass[m]
        raw_vecs = np.asarray([[s.dx_m, s.dy_m] for s in grp], dtype=float)
        pred_vecs = np.asarray([[-c_mu * s.vx_mps + bias_xy[0], -c_mu * s.vy_mps + bias_xy[1]] for s in grp], dtype=float)
        res_vecs = raw_vecs - pred_vecs

        dof = max(1, 2 * len(grp) - 1)
        ss_res = float(np.sum(res_vecs ** 2))
        sigma_aero = math.sqrt(ss_res / dof)
        sigma_by_mass[m] = round(sigma_aero, 6)

        # 总平方和相对零原点的方差解释率（反映消偏带来的误差下降）
        ss_raw = float(np.sum(raw_vecs ** 2))
        raw_rmse = math.sqrt(ss_raw / max(1, len(grp)))
        debias_rmse = math.sqrt(ss_res / max(1, len(grp)))
        r2_vs_zero = 1.0 - (ss_res / ss_raw) if ss_raw > 1e-12 else 0.0
        res_mean_norm = float(np.linalg.norm(np.mean(res_vecs, axis=0)))

        # 若 CSV 含 B 机跟飞误差，同步估计 σ_track；否则插值继承默认值
        trk_pts = [[s.track_err_x_m, s.track_err_y_m] for s in grp
                   if s.track_err_x_m is not None and s.track_err_y_m is not None]
        if len(trk_pts) >= 2:
            trk_arr = np.asarray(trk_pts, dtype=float)
            sigma_trk = math.sqrt(float(np.sum(trk_arr ** 2)) / max(1, 2 * len(trk_pts)))
            track_source = 'measured'
        else:
            ks = sorted(fallback_track.keys())
            vs = [float(fallback_track[k]) for k in ks]
            sigma_trk = float(np.interp(m, ks, vs))
            track_source = 'default_prior'
        track_by_mass[m] = round(sigma_trk, 6)

        per_mass_report[f'{int(round(m * 1000))}g'] = {
            'mass_kg': m,
            'n_samples': len(grp),
            'c_mu_s': c_mu,
            'sigma_aero_m': round(sigma_aero, 6),
            'sigma_track_m': round(sigma_trk, 6),
            'track_source': track_source,
            'raw_rmse_m': round(raw_rmse, 6),
            'debiased_rmse_m': round(debias_rmse, 6),
            'residual_mean_norm_m': round(res_mean_norm, 6),
            'variance_reduction_r2': round(r2_vs_zero, 4),
        }

    table = cc.AeroCalibrationTable(
        mean_coeff_by_mass=mean_coeff_by_mass,
        sigma_by_mass=sigma_by_mass,
        track_by_mass=track_by_mass,
        static_bias_xy=bias_xy,
    )

    # 核算在拟合标定表下的 C1 精确 Rice 释放阈值（ε=0.05, v_A=1.0 m/s）
    rice_preview: Dict[str, Dict[str, float]] = {}
    for m in masses:
        T_val, sm_val = cc.cert_threshold_physical(
            eps=0.05, r_eff=0.22, margin=0.04, mass_kg=m, v_a=1.0,
            sigma_rel_eff=0.002, sigma_tau_servo=0.015, aero_table=table,
        )
        rice_preview[f'{int(round(m * 1000))}g'] = {
            'sigma_m_at_1mps': round(sm_val, 5),
            'T_exact_eps005_m': round(T_val, 5),
        }

    report: Dict[str, Any] = {
        'generated_at_utc': datetime.now(timezone.utc).isoformat(),
        'n_total_samples': len(samples),
        'masses_kg': masses,
        'static_bias_xy_m': list(bias_xy),
        'per_mass': per_mass_report,
        'rice_certificate_preview': rice_preview,
        'aero_calibration': table.to_dict(),
    }
    return table, report


def plot_aero_calibration(
    table: cc.AeroCalibrationTable,
    report: Dict[str, Any],
    samples: Sequence[DropSample],
    out_stem: Path,
    is_mock: bool = False,
) -> List[Path]:
    """绘制期刊级下洗流均值-方差正交分解双联图（均值漂移回归 + 随机残差对比）。"""
    setup_pub_style()
    masses = sorted(table.mean_coeff_by_mass.keys())
    colors = ['#0072B2', '#009E73', '#D55E00', '#CC79A7', '#E69F00']
    markers = ['o', 's', '^', 'D', 'v']

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(9.4, 3.65))

    # (a) 确定性均值飘移（沿速度方向投影 -Δp·v̂）随巡航速度 v_A 线性回归
    v_max = max((s.speed_mps for s in samples), default=1.2)
    v_line = np.linspace(0.0, max(1.25, v_max * 1.05), 100)
    bx, by = table.static_bias_xy

    for idx, m in enumerate(masses):
        color = colors[idx % len(colors)]
        marker = markers[idx % len(markers)]
        grp = [s for s in samples if round(s.mass_kg, 3) == m]
        # 按速度档位聚合均值与误差棒
        speed_bins: Dict[float, List[float]] = {}
        for s in grp:
            v_bin = round(s.speed_mps, 1)
            if s.speed_mps > 0.05:
                # 沿逆风方向（-v_hat）的去静态偏置投影
                ux, uy = s.vx_mps / s.speed_mps, s.vy_mps / s.speed_mps
                along = -((s.dx_m - bx) * ux + (s.dy_m - by) * uy)
            else:
                along = math.hypot(s.dx_m - bx, s.dy_m - by) * 0.0
            speed_bins.setdefault(v_bin, []).append(along * 100.0)  # cm
        xs = sorted(speed_bins.keys())
        x_shift = (idx - (len(masses) - 1) / 2.0) * 0.018
        xs_plot = [x + (x_shift if x > 0.05 else 0.0) for x in xs]
        ys = [float(np.mean(speed_bins[v])) for v in xs]
        yerr = [float(np.std(speed_bins[v], ddof=1)) if len(speed_bins[v]) > 1 else 0.0 for v in xs]
        c_mu = table.mean_coeff_by_mass[m]
        ax1.errorbar(xs_plot, ys, yerr=yerr, fmt=marker, color=color, capsize=3, markersize=5.5,
                     alpha=0.9, label=f'{int(round(m*1000))} g ($c_\\mu={c_mu:.3f}$ s)')
        ax1.plot(v_line, c_mu * v_line * 100.0, color=color, linestyle='-', linewidth=1.7, alpha=0.85)

    ax1.set_xlabel(r'Cruise Speed $v_A$ (m/s)')
    all_neg = all(table.mean_coeff_by_mass[m] < 0.0 for m in masses)
    if all_neg:
        ax1.set_ylabel(r'Along-Track Drift $-\Delta p \cdot \hat{v}_A$ (cm)')
        ax1.legend(loc='lower left', fontsize=7.8)
    else:
        ax1.set_ylabel(r'Deterministic Backward Drift $\|\mu_{\mathrm{aero}}\|$ (cm)')
        ax1.legend(loc='upper left', fontsize=7.8)
    ax1.set_title(r'(a) Deterministic Downwash Drift $\mu_{\mathrm{aero}}(\hat{m}_p, v_A)$')
    ax1.grid(True, alpha=0.65)

    # (b) 去偏前总 RMSE vs 去偏后随机残差 σ_aero 对比柱状图
    labels = [f'{int(round(m * 1000))} g' for m in masses]
    x_pos = np.arange(len(masses))
    width = 0.27
    raw_cm = [report['per_mass'][f'{int(round(m*1000))}g']['raw_rmse_m'] * 100.0 for m in masses]
    deb_cm = [report['per_mass'][f'{int(round(m*1000))}g']['debiased_rmse_m'] * 100.0 for m in masses]
    sig_cm = [table.sigma_by_mass[m] * 100.0 for m in masses]

    b1 = ax2.bar(x_pos - width, raw_cm, width, color='#D55E00', alpha=0.80, label='Raw 2D RMSE (No Debias)')
    b2 = ax2.bar(x_pos, deb_cm, width, color='#0072B2', alpha=0.85, label='Debiased 2D Residual RMSE')
    b3 = ax2.bar(x_pos + width, sig_cm, width, color='#009E73', alpha=0.85, label=r'Fitted $\sigma_{\mathrm{aero}}$ (Per-Axis)')
    for bars in (b1, b2, b3):
        for bar in bars:
            h = bar.get_height()
            ax2.text(bar.get_x() + bar.get_width() / 2.0, h + 0.12, f'{h:.1f}',
                     ha='center', va='bottom', fontsize=7.2)

    ax2.set_xticks(x_pos)
    ax2.set_xticklabels(labels)
    ax2.set_xlabel(r'Payload Mass $m_p$')
    ax2.set_ylabel('Horizontal Dispersion / RMSE (cm)')
    ax2.set_ylim(0, max(raw_cm + deb_cm + sig_cm) * 1.25 + 0.5)
    ax2.set_title(r'(b) Mean-Variance Orthogonal Decomposition')
    ax2.grid(True, axis='y', alpha=0.65)
    ax2.legend(loc='upper right', fontsize=7.5)

    if is_mock:
        fig.suptitle('Downwash Mean-Variance Calibration [MOCK SELF-TEST PREVIEW]', fontsize=10.5, color='#666666', y=1.02)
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
        description='动捕离线落点 CSV → AeroCalibrationTable 下洗流均值-方差正交分解拟合脚本',
    )
    mode = p.add_mutually_exclusive_group(required=True)
    mode.add_argument('--mock', action='store_true', help='离线自测模式：生成 100/200/300g 模拟动捕落点并拟合验证')
    mode.add_argument('--input-csv', type=Path, help='动捕离线 CSV 落点记录路径')

    p.add_argument('--seed', type=int, default=2026, help='--mock 随机种子')
    p.add_argument('--reps-per-cell', type=int, default=12, help='--mock 每个 (质量, 速度) 网格重复次数')
    p.add_argument('--out-json', type=Path, default=None, help='标定表 JSON 输出路径（可直接被 AeroCalibrationTable.from_file 加载）')
    p.add_argument('--out-yaml', type=Path, default=None, help='标定表 YAML 输出路径（可选，同样可直接加载）')
    p.add_argument('--out-csv', type=Path, default=None, help='--mock 原始模拟 CSV 输出路径')
    p.add_argument('--out-fig', type=Path, default=None, help='矢量图输出路径前缀')
    p.add_argument('--no-plot', action='store_true', help='跳过绘图仅导出标定表')
    return p


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = build_arg_parser().parse_args(argv)
    is_mock = bool(args.mock)

    if is_mock:
        samples = generate_mock_drop_samples(reps_per_cell=args.reps_per_cell, seed=args.seed)
        default_json = ROOT / 'report' / 'bench_mock' / 'calib_aero_mock.json'
        default_yaml = ROOT / 'report' / 'bench_mock' / 'calib_aero_mock.yaml'
        default_fig = ROOT / 'report' / 'bench_mock' / 'fig_bench_aero_mock'
        default_csv = ROOT / 'report' / 'bench_mock' / 'calib_aero_mock.csv'
    else:
        samples = load_drop_csv(args.input_csv)
        default_json = ROOT / 'report' / 'calib_aero_table.json'
        default_yaml = ROOT / 'config' / 'aero_calibration.yaml'
        default_fig = ROOT / 'report' / 'paper_figures' / 'fig_real_aero_calibration'
        default_csv = None

    out_json = args.out_json or default_json
    out_yaml = args.out_yaml or default_yaml
    out_fig = args.out_fig or default_fig
    out_csv = args.out_csv or default_csv

    if out_csv is not None:
        save_drop_csv(out_csv, samples)

    table, report = fit_aero_calibration(samples)
    report['mode'] = 'mock' if is_mock else 'csv'

    # 导出 JSON（同时兼容 AeroCalibrationTable.from_file 与完整诊断报告）
    out_json.parent.mkdir(parents=True, exist_ok=True)
    out_json.write_text(json.dumps(report, indent=2, ensure_ascii=False) + '\n', encoding='utf-8')
    # 导出紧凑 YAML 供节点配置加载
    table.save(out_yaml, extra_metadata={'source_mode': report['mode'], 'n_samples': report['n_total_samples']})

    # 当场回读验证 AeroCalibrationTable.from_file 100% 兼容
    reloaded_json = cc.AeroCalibrationTable.from_file(out_json)
    reloaded_yaml = cc.AeroCalibrationTable.from_file(out_yaml)
    assert reloaded_json.to_dict() == table.to_dict(), 'JSON round-trip mismatch'
    assert reloaded_yaml.to_dict() == table.to_dict(), 'YAML round-trip mismatch'

    figs: List[Path] = []
    if not args.no_plot:
        figs = plot_aero_calibration(table, report, samples, out_fig, is_mock=is_mock)

    summary = ', '.join(
        f'{k}: c_μ={v["c_mu_s"]:.3f}s σ={v["sigma_aero_m"]*100:.2f}cm'
        for k, v in report['per_mass'].items()
    )
    print(f'✅ 下洗流均值-方差正交拟合完成 ({report["mode"]}, N={len(samples)}): {summary}')
    print(f'   JSON → {out_json} (已通过 AeroCalibrationTable.from_file 回读校验)')
    print(f'   YAML → {out_yaml}')
    if figs:
        print(f'   FIG  → {figs[0]} & {figs[1]}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
