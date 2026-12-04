#!/usr/bin/env python3
"""run_gz_paired_validation.py —— 同工况配对 PX4-1.16 + Gazebo 物理闭环消融与基线验证。

在同一物理场景与参数下依次运行 5 组方法，保存全部原始 launch/px4 日志，
解析真实物理闭环指标（Outcome / Release / XY Err / rel_v / min_relA / min_h / z_B_min / Failsafe），
输出 report/gz_paired/paired_results.json、paired_summary.md，并重绘 fig_gz_matrix_comparison.{png,pdf}。
"""
from __future__ import annotations

import json
import math
import os
import re
import shutil
import subprocess
import time
from pathlib import Path
from typing import Any, Dict, List, Optional

REPO_ROOT = Path(__file__).resolve().parents[2]
OUT_DIR = REPO_ROOT / 'report' / 'gz_paired'
FIG_DIR = REPO_ROOT / 'report' / 'paper_figures'
M6_LOG_DIR = Path.home() / 'payload_catch_m6'
PX4_LOG_DIR = Path.home() / 'px4_logs'

# 统一物理工况：MODE=paper（A=3.25m, B=1.80m, d=0.20s, 盲接 + 温和下潜 + 6平面围栏）
PAIRED_CASES = [
    {
        'id': 'Full_Proposed',
        'label': 'Full Proposed (C1-C5)',
        'launch_extra': '',
    },
    {
        'id': 'Abl_StateOnly',
        'label': 'Abl: State-Only (No Intent)',
        'launch_extra': 'use_intent:=false',
    },
    {
        'id': 'Abl_NoAeroDebias',
        'label': 'Abl: No Aero Debias',
        'launch_extra': 'aero_debias_enable:=false',
    },
    {
        'id': 'Ext2_UndelayedSphericalCBF',
        'label': 'Ext2: Undelayed Sph. CBF',
        'launch_extra': 'keepout_mode:=cbf keepout_delay_s:=0.0',
    },
    {
        'id': 'Abl_AbsSigma',
        'label': 'Abl: Abs-Sigma (T=0)',
        'launch_extra': 'use_abs_sigma:=true',
    },
]


def parse_launch_log(log_text: str, px4_a_text: str, px4_b_text: str) -> Dict[str, Any]:
    """从 launch.log 与 PX4 日志提取真实物理闭环指标。"""
    captured = bool(re.search(r'STACK CAPTURED', log_text))
    released = bool(re.search(r'PAYLOAD RELEASED|已与 A 分离', log_text))
    refused_t0 = bool(re.search(r'T=0\.000|cert.*infeasible|T=0\b', log_text))

    xy_err_cm: Optional[float] = None
    rel_v_mps: Optional[float] = None
    m_cap = re.search(
        r'STACK CAPTURED[^\n]*?horiz=([0-9.]+)\s*m[^\n]*?(?:rel_v=([0-9.]+)\s*m/s)?',
        log_text,
    )
    if m_cap:
        xy_err_cm = round(float(m_cap.group(1)) * 100.0, 2)
        if m_cap.group(2):
            rel_v_mps = round(float(m_cap.group(2)), 3)

    # 提取 B phase 日志中的最小机间距离 min_relA 与 B 最低高度 z_B_min（NED z 向上为负，高度 = -z）
    rel_a_vals = [float(x) for x in re.findall(r'relA=([0-9.]+)', log_text)]
    min_rel_a_vals = [float(x) for x in re.findall(r'min_relA=([0-9.]+)', log_text)]
    all_rel_a = rel_a_vals + min_rel_a_vals
    min_rel_a_m = round(min(all_rel_a), 3) if all_rel_a else None

    # 近似椭球最小屏障值（基于垂向主导分离 min_relA 与 c=1.10m 的保守下界）
    min_h_est = round((min_rel_a_m / 1.10) ** 2 - 1.0, 3) if min_rel_a_m is not None else None

    # 从 B phase 日志中提取高度（pos_w=[x y z]，NED z 向上为负，高度 = -z）
    z_b_alts: List[float] = []
    for m_line in re.finditer(
        r'B phase=(ALIGN|FORMATION|DIVE|CAPTURED|MISS|HOLD)[^\n]*?pos_w=\[\s*[-0-9.]+\s+[-0-9.]+\s+([-0-9.]+)\s*\]',
        log_text,
    ):
        z_ned = float(m_line.group(2))
        alt = -z_ned if z_ned < 0 else z_ned
        if alt > 0.2:
            z_b_alts.append(alt)
    z_b_min_m = round(min(z_b_alts), 3) if z_b_alts else None

    failsafe_a = bool(re.search(r'Failsafe', px4_a_text))
    failsafe_b = bool(re.search(r'Failsafe', px4_b_text))

    if captured:
        outcome = 'Captured'
    elif refused_t0 and not released:
        outcome = 'Refused (T=0)'
    elif not released:
        outcome = 'Safe Abort'
    else:
        outcome = 'Missed'

    return {
        'outcome': outcome,
        'released': released,
        'captured': captured,
        'xy_err_cm': xy_err_cm,
        'rel_v_mps': rel_v_mps,
        'min_rel_a_m': min_rel_a_m,
        'min_h_est': min_h_est,
        'z_b_min_m': z_b_min_m,
        'failsafe': bool(failsafe_a or failsafe_b),
    }


def run_case(case: Dict[str, str], run_s: int = 75) -> Dict[str, Any]:
    cid = case['id']
    print(f'\n=== [GZ Paired] Running {cid} ({case["label"]}) ===', flush=True)
    env = os.environ.copy()
    env['MODE'] = 'paper'
    if case['launch_extra']:
        env['LAUNCH_EXTRA'] = case['launch_extra']
    else:
        env.pop('LAUNCH_EXTRA', None)

    t0 = time.time()
    proc = subprocess.run(
        ['bash', str(REPO_ROOT / 'run_m6_sitl.sh'), str(run_s)],
        env=env,
        cwd=str(REPO_ROOT),
        capture_output=True,
        text=True,
    )
    elapsed = round(time.time() - t0, 1)

    case_dir = OUT_DIR / cid
    case_dir.mkdir(parents=True, exist_ok=True)
    (case_dir / 'stdout.log').write_text(proc.stdout, encoding='utf-8', errors='replace')
    (case_dir / 'stderr.log').write_text(proc.stderr, encoding='utf-8', errors='replace')

    for fname in ('launch.log', 'preflight.json'):
        src = M6_LOG_DIR / fname
        if src.exists():
            shutil.copy2(src, case_dir / fname)
    for fname in ('px4_0.log', 'px4_1.log'):
        src = PX4_LOG_DIR / fname
        if src.exists():
            shutil.copy2(src, case_dir / fname)

    launch_txt = (case_dir / 'launch.log').read_text(encoding='utf-8', errors='replace') if (case_dir / 'launch.log').exists() else ''
    px4_a_txt = (case_dir / 'px4_0.log').read_text(encoding='utf-8', errors='replace') if (case_dir / 'px4_0.log').exists() else ''
    px4_b_txt = (case_dir / 'px4_1.log').read_text(encoding='utf-8', errors='replace') if (case_dir / 'px4_1.log').exists() else ''

    metrics = parse_launch_log(launch_txt, px4_a_txt, px4_b_txt)
    metrics.update({
        'id': cid,
        'label': case['label'],
        'launch_extra': case['launch_extra'],
        'exit_code': proc.returncode,
        'elapsed_s': elapsed,
    })
    print(
        f'  -> outcome={metrics["outcome"]}, released={metrics["released"]}, '
        f'xy_err_cm={metrics["xy_err_cm"]}, min_relA={metrics["min_rel_a_m"]}, '
        f'z_b_min={metrics["z_b_min_m"]}, failsafe={metrics["failsafe"]} ({elapsed}s)',
        flush=True,
    )
    return metrics


def plot_paired_matrix(results: List[Dict[str, Any]]) -> None:
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import numpy as np

    plt.rcParams.update({
        'font.family': 'DejaVu Sans',
        'font.size': 9.5,
        'axes.titlesize': 10.5,
        'axes.labelsize': 9.5,
        'xtick.labelsize': 8.2,
        'ytick.labelsize': 8.5,
        'axes.grid': True,
        'grid.alpha': 0.28,
        'grid.linestyle': '--',
        'figure.dpi': 300,
        'savefig.dpi': 300,
    })

    labels = [r['label'].replace(' (C1-C5)', '\n(C1-C5)').replace(' (No Intent)', '\n(No Intent)').replace(' (T=0)', '\n(T=0)') for r in results]
    x = np.arange(len(results))

    fig, (ax1, ax2, ax3) = plt.subplots(1, 3, figsize=(13.2, 4.1))

    # (a) min_relA (m) vs vertical safety semi-axis c = 1.10 m
    min_d = [r['min_rel_a_m'] if r['min_rel_a_m'] is not None else 0.0 for r in results]
    colors_a = ['#0072B2' if (v >= 1.10) else '#D55E00' for v in min_d]
    bars1 = ax1.bar(x, min_d, color=colors_a, width=0.58, edgecolor='#222222', linewidth=0.7)
    ax1.axhline(1.10, color='#D55E00', linestyle='--', linewidth=1.2, label='Ellipsoid c = 1.10 m')
    ax1.set_title('(a) Min Inter-UAV Separation')
    ax1.set_ylabel(r'$\min_t \|\mathbf{r}(t)\|$ (m)')
    ax1.set_xticks(x)
    ax1.set_xticklabels(labels, rotation=16, ha='right')
    ax1.set_ylim(0.0, max(max(min_d) * 1.18, 1.85))
    ax1.legend(loc='lower right', fontsize=8.0)
    for b, r in zip(bars1, results):
        val = r['min_rel_a_m']
        txt = f'{val:.2f} m' if val is not None else 'N/A'
        ax1.text(b.get_x() + b.get_width() / 2, b.get_height() + 0.04, txt, ha='center', va='bottom', fontsize=7.8)

    # (b) z_B_min (m) vs floor 0.80 m
    zb = [r['z_b_min_m'] if r['z_b_min_m'] is not None else 0.0 for r in results]
    colors_b = ['#009E73' if v >= 0.80 else '#D55E00' for v in zb]
    bars2 = ax2.bar(x, zb, color=colors_b, width=0.58, edgecolor='#222222', linewidth=0.7)
    ax2.axhline(0.80, color='#D55E00', linestyle='--', linewidth=1.2, label='Safety Floor 0.80 m')
    ax2.set_title('(b) Min Catcher Altitude')
    ax2.set_ylabel(r'$z_{B,\min}$ (m)')
    ax2.set_xticks(x)
    ax2.set_xticklabels(labels, rotation=16, ha='right')
    ax2.set_ylim(0.0, max(max(zb) * 1.18, 2.05))
    ax2.legend(loc='lower right', fontsize=8.0)
    for b, r in zip(bars2, results):
        val = r['z_b_min_m']
        txt = f'{val:.2f} m' if val is not None else 'N/A'
        ax2.text(b.get_x() + b.get_width() / 2, b.get_height() + 0.04, txt, ha='center', va='bottom', fontsize=7.8)

    # (c) Horizontal Error (cm) + Outcome tag
    xy = [r['xy_err_cm'] if r['xy_err_cm'] is not None else 0.0 for r in results]
    colors_c = ['#0072B2' if r['captured'] else '#999999' for r in results]
    bars3 = ax3.bar(x, xy, color=colors_c, width=0.58, edgecolor='#222222', linewidth=0.7)
    ax3.axhline(18.0, color='#009E73', linestyle=':', linewidth=1.2, label='Cert Radius R = 18 cm')
    ax3.axhline(22.0, color='#D55E00', linestyle='--', linewidth=1.2, label='Eff Radius r_eff = 22 cm')
    ax3.set_title('(c) Blind-Catch Error & Outcome')
    ax3.set_ylabel('Horizontal Error (cm)')
    ax3.set_xticks(x)
    ax3.set_xticklabels(labels, rotation=16, ha='right')
    ax3.set_ylim(0.0, max(max(xy) * 1.35, 26.0))
    ax3.legend(loc='upper right', fontsize=7.6)
    for b, r in zip(bars3, results):
        txt = f'{r["xy_err_cm"]:.1f} cm\n({r["outcome"]})' if r['xy_err_cm'] is not None else r['outcome']
        ax3.text(b.get_x() + b.get_width() / 2, b.get_height() + 0.8, txt, ha='center', va='bottom', fontsize=7.5, fontweight='bold')

    for ax in (ax1, ax2, ax3):
        ax.spines['top'].set_visible(False)
        ax.spines['right'].set_visible(False)

    fig.tight_layout()
    FIG_DIR.mkdir(parents=True, exist_ok=True)
    for ext in ('png', 'pdf'):
        fig.savefig(FIG_DIR / f'fig_gz_matrix_comparison.{ext}', bbox_inches='tight')
    plt.close(fig)
    print(f'Saved updated figure: {FIG_DIR / "fig_gz_matrix_comparison.pdf"}', flush=True)


def write_summary(results: List[Dict[str, Any]]) -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    (OUT_DIR / 'paired_results.json').write_text(
        json.dumps({'config': {'mode': 'paper', 'a_alt_m': 3.25, 'b_alt_m': 1.80, 'delay_s': 0.20}, 'cases': results},
                   indent=2, ensure_ascii=False),
        encoding='utf-8',
    )
    lines = [
        '# PX4-1.16 + Gazebo 同工况配对物理闭环对照结果',
        '',
        '> 统一物理工况：`MODE=paper`（`A_ALT=3.25 m`, `B_ALT=1.80 m`, `d=0.20 s`, 盲接 + 温和下潜 + 6 平面围栏）',
        '',
        '| Method | Outcome | Released | XY Err (cm) | Rel. v (m/s) | min ‖r‖ (m) | min h_est | z_B_min (m) | Failsafe |',
        '| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |',
    ]
    for r in results:
        xy = f'{r["xy_err_cm"]:.1f}' if r['xy_err_cm'] is not None else '---'
        rv = f'{r["rel_v_mps"]:.2f}' if r['rel_v_mps'] is not None else '---'
        md = f'{r["min_rel_a_m"]:.3f}' if r['min_rel_a_m'] is not None else '---'
        mh = f'{r["min_h_est"]:+.3f}' if r['min_h_est'] is not None else '---'
        zb = f'{r["z_b_min_m"]:.3f}' if r['z_b_min_m'] is not None else '---'
        lines.append(
            f'| {r["label"]} | {r["outcome"]} | {"Yes" if r["released"] else "No"} | {xy} | {rv} | {md} | {mh} | {zb} | {"Yes" if r["failsafe"] else "No"} |'
        )
    (OUT_DIR / 'paired_summary.md').write_text('\n'.join(lines) + '\n', encoding='utf-8')
    print(f'Saved summary: {OUT_DIR / "paired_summary.md"}', flush=True)


def main() -> int:
    results = [run_case(c, run_s=75) for c in PAIRED_CASES]
    write_summary(results)
    plot_paired_matrix(results)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
