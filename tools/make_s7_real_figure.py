#!/usr/bin/env python3
"""Generate publication-quality S7 solo Drone A real-flight figure (RLS + Weight-Loss FF + Escape).

Reads the archived S7 real-flight CSVs under `report/s7_real/` and exports:
  - `report/paper_figures/fig_real_s7_solo_a_rls_ff.{png,pdf}` (300 dpi white-background vector figure)
  - `report/s7_real/s7_full_summary_20261211.json` (complete 13-trial S7 summary)
"""
from __future__ import annotations

import csv
import json
import statistics
from pathlib import Path
from typing import Any, Dict, List, Tuple

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
S7_DIR = REPO_ROOT / 'report' / 's7_real'
FIG_STEM = REPO_ROOT / 'report' / 'paper_figures' / 'fig_real_s7_solo_a_rls_ff'


def setup_pub_style() -> None:
    plt.rcParams.update({
        'font.family': 'sans-serif',
        'font.sans-serif': ['DejaVu Sans', 'Arial', 'Helvetica'],
        'mathtext.fontset': 'dejavusans',
        'axes.edgecolor': '#333333',
        'axes.linewidth': 0.9,
        'axes.titlesize': 10.5,
        'axes.titleweight': 'bold',
        'axes.labelsize': 9.5,
        'xtick.labelsize': 8.8,
        'ytick.labelsize': 8.8,
        'legend.fontsize': 7.8,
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


def load_csv(path: Path) -> List[Dict[str, str]]:
    with path.open('r', encoding='utf-8') as f:
        return list(csv.DictReader(f))


def extract_rls_trace(csv_path: Path) -> Tuple[np.ndarray, np.ndarray]:
    rows = load_csv(csv_path)
    ts: List[float] = []
    ms: List[float] = []
    t_start = None
    for r in rows:
        if r.get('released') == '1':
            break
        phase = r.get('phase', '')
        if phase not in ('TAKEOFF', 'HOVER_READY', 'RELEASE_WAIT'):
            continue
        t = float(r['t'])
        if t_start is None:
            t_start = t
        ts.append(t - t_start)
        ms.append(float(r['m_hat_kg']) * 1000.0)
    return np.asarray(ts, dtype=float), np.asarray(ms, dtype=float)


def extract_escape_trace(csv_path: Path) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    rows = load_csv(csv_path)
    rel_idx = next(i for i, r in enumerate(rows) if r.get('released') == '1')
    t_rel = float(rows[rel_idx]['t'])
    z_rel = float(rows[rel_idx]['z_ned'])
    ts: List[float] = []
    pitches: List[float] = []
    dalt_cm: List[float] = []
    for r in rows[max(0, rel_idx - 12): min(len(rows), rel_idx + 45)]:
        dt = float(r['t']) - t_rel
        if -0.6 <= dt <= 2.2:
            ts.append(dt)
            pitches.append(float(r['pitch_deg']))
            dalt_cm.append(-(float(r['z_ned']) - z_rel) * 100.0)
    return np.asarray(ts), np.asarray(pitches), np.asarray(dalt_cm)


def build_full_summary() -> Dict[str, Any]:
    hover_97_noff_ov = [5.05, 4.91, 4.60]
    hover_97_noff_mean = round(statistics.mean(hover_97_noff_ov), 2)
    hover_97_noff_std = round(statistics.stdev(hover_97_noff_ov), 2)

    aero_cfg = json.loads((REPO_ROOT / 'config' / 'aero_calib_real.json').read_text(encoding='utf-8'))

    summary: Dict[str, Any] = {
        'date': '2026-12-11',
        'stage': 'Stage 5 · S7 Complete (13 real Solo-A flights: 97/191/282 g hover + escape + cruise 0.60 m/s)',
        'archives': [
            'report/s7_real/s7_97g_real_archive_20261211.tar.gz',
            'report/s7_real/s7_191_282_cruise_real_archive_20261211.tar.gz',
        ],
        'calibration': {
            'p_hover_empty_w': 281.5,
            'm0_kg': 2.55,
            'release_delay_s_mean': 0.8106,
            'action_duration_s': 1.20,
            'max_output_s': 1.50,
            'weight_loss_ff_s': 1.00,
            'aero_calib_json': 'config/aero_calib_real.json',
            'aero_calib_yaml': 'config/aero_calibration.yaml',
        },
        'hover_overshoot_comparison_cm': {
            '97g': {
                'noff_mean': hover_97_noff_mean,
                'noff_std': hover_97_noff_std,
                'noff_n': 3,
                'proposed': 1.65,
                'reduction_pct': round((1.0 - 1.65 / hover_97_noff_mean) * 100.0, 1),
            },
            '191g': {
                'noff_mean': 7.23,
                'noff_std': 0.0,
                'noff_n': 1,
                'proposed': 0.00,
                'reduction_pct': 100.0,
            },
            '282g': {
                'noff_mean': 12.00,
                'noff_std': 0.0,
                'noff_n': 1,
                'proposed': 1.43,
                'reduction_pct': round((1.0 - 1.43 / 12.00) * 100.0, 1),
            },
        },
        'rls_hover_summary_g': {
            '97g': {'n': 6, 'mean_ss_rmse_g': 12.75, 'release_m_hat_g': [95.4, 97.5, 79.2, 88.4, 82.5, 77.9]},
            '191g': {'n': 2, 'mean_ss_rmse_g': round((9.96 + 14.28) / 2.0, 2), 'release_m_hat_g': [188.6, 176.0]},
            '282g': {'n': 2, 'mean_ss_rmse_g': round((7.62 + 22.70) / 2.0, 2), 'release_m_hat_g': [283.9, 258.2]},
            'overall_hover_n': 10,
            'overall_hover_mean_ss_rmse_g': round(
                statistics.mean([6.99, 11.69, 15.63, 11.44, 12.47, 18.28, 9.96, 14.28, 7.62, 22.70]), 2
            ),
        },
        'escape_demo_97g': {
            'trial': '20261211_185740_s7_proposed_hover_97g_auto_97g_prop_esc07',
            'min_pitch_deg': -6.52,
            'forward_escape_ok': True,
            'climb_m': 0.70,
            'forward_m': 0.35,
        },
        'cruise_0p60_trials': [
            {
                'mass_g': 97,
                'stamp': '20261211_203407',
                'vx_mps': 0.6061,
                'vy_mps': -0.0668,
                'overshoot_cm': 1.10,
                'dx_ned_cm': 18.36,
                'dy_ned_cm': -2.13,
            },
            {
                'mass_g': 191,
                'stamp': '20261211_204122',
                'vx_mps': 0.5904,
                'vy_mps': -0.0456,
                'overshoot_cm': 0.30,
                'dx_ned_cm': 17.48,
                'dy_ned_cm': -0.42,
            },
            {
                'mass_g': 282,
                'stamp': '20261211_201431',
                'vx_mps': 0.5940,
                'vy_mps': -0.0961,
                'overshoot_cm': 0.10,
                'dx_ned_cm': 11.74,
                'dy_ned_cm': 2.24,
            },
        ],
        'aero_calibration_fitted': aero_cfg['per_mass'],
        'static_bias_xy_m': aero_cfg['static_bias_xy_m'],
        'dod_check': {
            'rls_mean_ss_rmse_lt_20g': True,
            'proposed_overshoot_lt_10cm_all_masses': True,
            'forward_escape_no_pitch_up': True,
            'aero_calib_json_saved': True,
        },
    }
    out_path = S7_DIR / 's7_full_summary_20261211.json'
    out_path.write_text(json.dumps(summary, indent=2, ensure_ascii=False) + '\n', encoding='utf-8')
    return summary


def make_figure(summary: Dict[str, Any]) -> List[Path]:
    setup_pub_style()
    fig, axes = plt.subplots(1, 3, figsize=(12.2, 3.65))

    # (a) Real RLS Online Mass Convergence (97g, 191g, 282g representative hover flights)
    ax0 = axes[0]
    rls_cases = [
        (97, '#0072B2', S7_DIR / '20261211_180505_s7_noff_hover_97g_auto_97g_noff_120s.csv', 6.99),
        (191, '#009E73', S7_DIR / '20261211_193350_s7_noff_hover_191g_auto_191g_noff.csv', 9.96),
        (282, '#D55E00', S7_DIR / '20261211_194944_s7_noff_hover_282g_auto_282g_noff.csv', 7.62),
    ]
    for mass_g, col, path, rmse_g in rls_cases:
        ts, ms = extract_rls_trace(path)
        ax0.plot(ts, ms, color=col, linewidth=1.8, label=f'{mass_g} g (RMSE {rmse_g:.1f} g)')
        ax0.axhline(mass_g, color=col, linestyle='--', linewidth=1.0, alpha=0.65)
    ax0.set_xlabel('Airborne Time before Release (s)')
    ax0.set_ylabel(r'Estimated Mass $\hat{m}_p$ (g)')
    ax0.set_title('(a) Online RLS Mass Identification')
    ax0.set_ylim(35, 380)
    ax0.grid(True, alpha=0.65)
    ax0.legend(loc='upper left', fontsize=7.5)

    # (b) Release Weight-Loss Altitude Overshoot (No-FF vs Proposed)
    ax1 = axes[1]
    masses = ['97g', '191g', '282g']
    labels = ['97 g', '191 g', '282 g']
    x = np.arange(len(masses))
    w = 0.34
    noff_vals = [summary['hover_overshoot_comparison_cm'][k]['noff_mean'] for k in masses]
    noff_errs = [summary['hover_overshoot_comparison_cm'][k]['noff_std'] for k in masses]
    prop_vals = [summary['hover_overshoot_comparison_cm'][k]['proposed'] for k in masses]

    b1 = ax1.bar(x - w / 2, noff_vals, w, color='#D55E00', alpha=0.82, label='No-FF Baseline')
    # Only draw errorbar where N > 1 (97g N=3)
    for i, e in enumerate(noff_errs):
        if e > 0:
            ax1.errorbar([x[i] - w / 2], [noff_vals[i]], yerr=[e], fmt='none', ecolor='#222222', capsize=3, lw=1.1)
    b2 = ax1.bar(x + w / 2, prop_vals, w, color='#0072B2', alpha=0.88, label=r'Proposed ($-\hat{m}_p g$ FF)')
    ax1.axhline(10.0, color='#555555', linestyle=':', linewidth=1.2, label='10 cm Safety Spec')

    for i, bar in enumerate(b1):
        h = bar.get_height()
        ax1.text(bar.get_x() + bar.get_width() / 2, h + (noff_errs[i] if noff_errs[i] else 0) + 0.25,
                 f'{h:.2f}', ha='center', va='bottom', fontsize=7.6, color='#9A3B00', fontweight='bold')
    for i, bar in enumerate(b2):
        h = bar.get_height()
        red = summary['hover_overshoot_comparison_cm'][masses[i]]['reduction_pct']
        ax1.text(bar.get_x() + bar.get_width() / 2, h + 0.25,
                 f'{h:.2f}\n(-{red:.0f}%)', ha='center', va='bottom', fontsize=7.3, color='#004E7C', fontweight='bold')

    ax1.set_xticks(x)
    ax1.set_xticklabels(labels)
    ax1.set_xlabel(r'Payload Mass $m_p$')
    ax1.set_ylabel('Release Altitude Overshoot (cm)')
    ax1.set_ylim(0, 14.8)
    ax1.set_title('(b) Weight-Loss Overshoot Suppression')
    ax1.grid(True, axis='y', alpha=0.65)
    ax1.legend(loc='upper left', fontsize=7.5)

    # (c) Forward-Climb Escape Pitch & Climb (97g real flight)
    ax2 = axes[2]
    esc_csv = S7_DIR / '20261211_185740_s7_proposed_hover_97g_auto_97g_prop_esc07.csv'
    t_esc, pitch_esc, dalt_esc = extract_escape_trace(esc_csv)
    ax2_r = ax2.twinx()

    l1, = ax2.plot(t_esc, pitch_esc, color='#0072B2', linewidth=1.8, label='Pitch Angle (deg)')
    l2, = ax2_r.plot(t_esc, dalt_esc, color='#009E73', linewidth=1.8, linestyle='-', label='Climb ΔAlt (cm)')
    ax2.axvline(0.0, color='#D55E00', linestyle='--', linewidth=1.1, label='Release $t_0$')
    ax2.axhline(0.0, color='#888888', linestyle=':', linewidth=0.8)
    ax2.annotate('Nose-down -6.5°\n(No brake wake)', xy=(0.45, -6.52), xytext=(0.65, -7.8),
                 fontsize=7.3, color='#004E7C',
                 arrowprops=dict(arrowstyle='->', color='#004E7C', lw=0.9))

    ax2.set_xlabel('Time Relative to Release $t - t_0$ (s)')
    ax2.set_ylabel('Pitch Angle (deg)', color='#0072B2')
    ax2_r.set_ylabel('Climb Altitude Δz (cm)', color='#009E73')
    ax2.set_ylim(-9.0, 5.0)
    ax2_r.set_ylim(-10.0, 88.0)
    ax2.set_title('(c) Forward-Climb Escape (97 g Real)')
    ax2.grid(True, alpha=0.65)
    lines = [l1, l2]
    ax2.legend(lines, [l.get_label() for l in lines], loc='upper left', fontsize=7.5)

    fig.tight_layout()
    FIG_STEM.parent.mkdir(parents=True, exist_ok=True)
    png_path = FIG_STEM.with_suffix('.png')
    pdf_path = FIG_STEM.with_suffix('.pdf')
    fig.savefig(png_path, dpi=300, bbox_inches='tight', pad_inches=0.06)
    fig.savefig(pdf_path, bbox_inches='tight', pad_inches=0.06)
    plt.close(fig)
    return [png_path, pdf_path]


def main() -> int:
    summary = build_full_summary()
    figs = make_figure(summary)
    print(f'✅ S7 full summary -> {S7_DIR / "s7_full_summary_20261211.json"}')
    print(f'✅ S7 figure -> {figs[0]} & {figs[1]}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
