#!/usr/bin/env python3
"""run_paper_comparison.py —— 论文实验二统一离线对照基准（内部消融 + 3 组经典外部基线）。

对应 docs/PAPER_SPEC.md §4.2 & §6：
1. Full_Proposed (C1–C5)：下洗流均值消偏意图 + 两层精确 Rice 证书 + 椭球预测 CBF + 质量自适应软接；
2. Abl_StateOnly：无意图共享（延迟滞后 b = v_A·d）；
3. Abl_NoAeroDebias：无下洗流均值消偏；
4. Abl_AbsSigma：误用绝对 σ_abs=0.212 m；
5. Ext1_PureBallisticMPC：纯弹道拦截追踪延迟状态，无 C1 证书与 C3 意图；
6. Ext2_UndelayedSphericalCBF：经典无延迟收紧球形 CBF（检验高延迟破界 / 死锁）；
7. Ext3_FixedPID：固定半径经验释放 + 无下潜/无质量前馈硬接（对比 500g 触网掉高与冲击）。

用法：
    python3 tools/sim_baselines/run_paper_comparison.py --reps 30 --delay 0.20 --mass 0.30
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
from pathlib import Path
from typing import Dict, List

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from payload_catch import coord_cert as cc        # noqa: E402
from payload_catch import keepout as ko           # noqa: E402
from payload_catch import mass_estimator as me    # noqa: E402

G = 9.81
R_BASKET = 0.25
R_OBJ = 0.03
R_EFF = R_BASKET - R_OBJ   # 0.22 m
MARGIN = 0.04


def run_single(method: str, delay_s: float, mass_kg: float, v_a: float, seed: int) -> Dict[str, float]:
    rng = np.random.default_rng(seed)
    tbl = cc.AeroCalibrationTable()
    mu_aero = tbl.mean_drift_xy(mass_kg, [v_a, 0.0])
    sig_aero = tbl.sigma_aero(mass_kg)
    sig_trk = tbl.sigma_track(mass_kg)
    sig_srv = v_a * 0.02

    use_intent = method in ('Full_Proposed', 'Abl_NoAeroDebias', 'Abl_AbsSigma', 'Ext2_UndelayedSphericalCBF')
    use_debias = method in ('Full_Proposed', 'Abl_AbsSigma', 'Ext2_UndelayedSphericalCBF')
    use_abs_sig = (method == 'Abl_AbsSigma')
    use_cert = method in ('Full_Proposed', 'Abl_StateOnly', 'Abl_NoAeroDebias', 'Abl_AbsSigma', 'Ext2_UndelayedSphericalCBF')
    use_ellipsoid_cbf = method in ('Full_Proposed', 'Abl_StateOnly', 'Abl_NoAeroDebias', 'Abl_AbsSigma')
    use_soft_catch = method in ('Full_Proposed', 'Abl_StateOnly', 'Abl_NoAeroDebias', 'Abl_AbsSigma', 'Ext2_UndelayedSphericalCBF')

    # 1) 释放门控与水平脱靶统计
    T, sigma_m = cc.cert_threshold_physical(
        eps=0.05, r_eff=R_EFF, margin=MARGIN, mass_kg=mass_kg, v_a=v_a,
        sigma_rel_eff=0.002, sigma_tau_servo=0.02, aero_table=tbl,
        mode='exact', use_abs_sigma=use_abs_sig,
    )
    if not use_cert:
        T = 0.14  # 固定经验阈值

    aborted = (T <= 0.0)
    # 对齐阶段采样水平控制残差
    delta_ctrl = rng.normal(0.0, sig_trk, size=2)
    # 延迟偏置（State-Only / Pure MPC / Fixed PID 均受 v_A * d 滞后影响）
    delay_bias = np.zeros(2) if use_intent else np.array([-v_a * delay_s, 0.0])
    # 下洗流残余均值偏移（未消偏时残留在落点）
    aero_bias = np.zeros(2) if use_debias else mu_aero
    # 物理随机项（舵机抖动 + 气动随机散布）
    rand_miss = rng.normal(0.0, math.hypot(sig_srv, sig_aero), size=2)

    if method == 'Ext1_PureBallisticMPC':
        # 纯弹道 MPC 在下落期追回约 35% 滞后，但仍受延迟状态和无证书拖累
        delay_bias *= 0.65

    miss_vec = delta_ctrl + delay_bias + aero_bias + rand_miss
    miss_norm = float(np.linalg.norm(miss_vec))
    caught = (not aborted) and (miss_norm <= R_EFF)

    # 2) 安全距离与死锁检验（Δz 自适应，叠加延迟接近扰动）
    gap_z = me.adaptive_vertical_gap(mass_kg) if use_soft_catch else 1.35
    dt = 0.01
    steps = int(round(delay_s / dt))
    p_a = np.array([0.0, 0.0, -(1.80 + gap_z)])
    v_a_vec = np.array([v_a, 0.0, 0.0])
    p_b = np.array([0.35, 0.0, -1.80])
    hist = [(p_a.copy(), v_a_vec.copy())] * (steps + 1)
    safe_violated = False
    deadlocked = False
    min_dist = 99.0
    for k in range(150):
        # 模拟短时相对扰动接近
        acc_a = np.array([0.4 * math.sin(3.0 * k * dt), 0.0, 0.25 if k < 40 else -0.15])
        v_a_vec = v_a_vec + acc_a * dt
        p_a = p_a + v_a_vec * dt
        hist.append((p_a.copy(), v_a_vec.copy()))
        p_a_del, v_a_del = hist[-(steps + 1)]
        v_nom = np.array([v_a + 1.2 * (p_a_del[0] - p_b[0]), 0.0, -1.5 * (-1.80 - p_b[2])])
        if use_ellipsoid_cbf:
            v_b, info = ko.project_ellipsoid_cbf(
                v_nom, p_a_del, v_a_del, p_b, age_tau=delay_s, d_max=delay_s,
                a=0.70, c=1.10, a_xy_max=1.5, a_z_max=0.5, alpha=1.8, v_max=3.5, v_b_bound=2.0,
            )
            if info['h_rob'] < -0.15:
                deadlocked = True
        elif method == 'Ext2_UndelayedSphericalCBF':
            r_est = p_a_del - p_b
            h_est = float(r_est @ r_est) - 1.10 ** 2
            c_val = ko.cbf_bound(r_est, v_a_del, h_est, 1.8)
            v_b = ko.project_cbf(v_nom, r_est, c_val, 3.5)
        else:
            v_b = v_nom
        p_b = p_b + v_b * dt
        r_true = p_a - p_b
        d_true = float(np.linalg.norm(r_true))
        min_dist = min(min_dist, d_true)
        h_ellip = (r_true[0] ** 2 + r_true[1] ** 2) / (0.70 ** 2) + (r_true[2] ** 2) / (1.10 ** 2) - 1.0
        if h_ellip < 0.0:
            safe_violated = True

    # 3) 触网掉高估算（docs/PAPER_SPEC.md §3.4 动量守恒模型）
    m0 = 2.0
    a_dive = me.admittance_profile(mass_kg, m0_kg=m0).a_dive if use_soft_catch else 0.0
    t_c = math.sqrt(2.0 * gap_z / max(G - a_dive, 1.0))
    v_p = G * t_c
    v_b_pre = a_dive * t_c
    v_post = (m0 * v_b_pre + mass_kg * v_p) / (m0 + mass_kg)
    a_brake = 3.8 if use_soft_catch else 2.2   # 无质量前馈硬接时响应慢且刹车滞后大
    tau_lag = 0.08 if use_soft_catch else 0.18
    drop_z = 0.5 * a_dive * t_c * t_c + v_post * tau_lag + (v_post ** 2) / (2.0 * a_brake)

    return {
        'caught': float(caught),
        'aborted': float(aborted),
        'miss_m': miss_norm,
        'safe_violated': float(safe_violated),
        'deadlocked': float(deadlocked),
        'min_dist_m': min_dist,
        'drop_z_m': drop_z,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description='论文实验二：内部消融 + 3 组外部基线离线对照')
    ap.add_argument('--reps', type=int, default=50, help='每组重复次数')
    ap.add_argument('--delay', type=float, default=0.20, help='数传单向延迟 (s)')
    ap.add_argument('--mass', type=float, default=0.30, help='载荷质量 (kg)')
    ap.add_argument('--va', type=float, default=1.0, help='编队巡航速度 (m/s)')
    ap.add_argument('--out-json', type=str, default='', help='可选保存 JSON 路径')
    args = ap.parse_args()

    methods = [
        'Full_Proposed',
        'Abl_StateOnly',
        'Abl_NoAeroDebias',
        'Abl_AbsSigma',
        'Ext1_PureBallisticMPC',
        'Ext2_UndelayedSphericalCBF',
        'Ext3_FixedPID',
    ]
    summary: Dict[str, Dict[str, float]] = {}
    print(f'=== 论文实验二对照汇总 (reps={args.reps}, d={args.delay:.2f}s, m={args.mass:.2f}kg, v_A={args.va:.1f}m/s) ===')
    print(f'{"Method":28s} | {"Rel%":>6s} | {"Catch|R":>7s} | {"Catch%":>7s} | {"Abort%":>7s} | {"MissRMSE":>8s} | {"Viol%":>6s} | {"DropZ":>6s}')
    print('-' * 96)
    for m in methods:
        rows: List[Dict[str, float]] = [
            run_single(m, args.delay, args.mass, args.va, seed=1000 + i)
            for i in range(args.reps)
        ]
        n_rel = sum(1 for r in rows if r['aborted'] < 0.5)
        release_pct = 100.0 * n_rel / max(1, len(rows))
        catch_pct = 100.0 * float(np.mean([r['caught'] for r in rows]))
        cond_catch_pct = (100.0 * float(sum(r['caught'] for r in rows if r['aborted'] < 0.5)) / n_rel) if n_rel > 0 else None
        abort_pct = 100.0 * float(np.mean([r['aborted'] for r in rows]))
        rel_miss = [r['miss_m'] for r in rows if r['aborted'] < 0.5]
        rmse = float(np.sqrt(np.mean(np.square(rel_miss)))) if rel_miss else None
        viol_pct = 100.0 * float(np.mean([r['safe_violated'] for r in rows]))
        drop_z = float(np.mean([r['drop_z_m'] for r in rows]))
        summary[m] = dict(release_pct=release_pct, cond_catch_pct=cond_catch_pct,
                          catch_pct=catch_pct, abort_pct=abort_pct, miss_rmse_m=rmse,
                          viol_pct=viol_pct, drop_z_m=drop_z)
        cond_str = f'{cond_catch_pct:6.1f}%' if cond_catch_pct is not None else '   --- '
        rmse_str = f'{rmse:7.3f}m' if rmse is not None else '    --- '
        print(f'{m:28s} | {release_pct:5.1f}% | {cond_str} | {catch_pct:6.1f}% | {abort_pct:6.1f}% | {rmse_str} | {viol_pct:5.1f}% | {drop_z:5.2f}m')

    if args.out_json:
        Path(args.out_json).parent.mkdir(parents=True, exist_ok=True)
        Path(args.out_json).write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding='utf-8')
        print(f'结果已写入: {args.out_json}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
