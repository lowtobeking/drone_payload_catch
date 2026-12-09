#!/usr/bin/env python3
"""Generate publication-quality S6 solo Drone B real-flight comparison figure (No-FF vs Proposed).

Reads both `s6_noff_040m_summary.json` and `s6_proposed_040m_summary.json` along with
their cached timeseries CSVs (extracting from `.tar.gz` archives if needed), and exports
`report/paper_figures/fig_real_s6_solo_b_catch.{png,pdf}`.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
import tarfile
import tempfile
from pathlib import Path
from typing import Dict, List

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / 'tools') not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / 'tools'))


def extract_timeseries(
    summary: List[Dict[str, object]],
    archive_path: Path,
    out_csv: Path,
    pre_s: float = 1.0,
    post_s: float = 2.5,
) -> Dict[int, List[Dict[str, float]]]:
    from extract_s6_bag_to_csv import load_samples_from_bag

    by_mass: Dict[int, List[Dict[str, float]]] = {}
    all_rows: List[Dict[str, object]] = []

    with tempfile.TemporaryDirectory(prefix='s6_fig_') as tmpdir:
        tmp = Path(tmpdir)
        with tarfile.open(archive_path, 'r:gz') as tf:
            tf.extractall(tmp)

        for item in summary:
            mass_g = int(item['mass_g'])
            bag_name = str(item['bag_name'])
            t_hit = float(item['t_hit_rel_s'])
            z_pre = float(item['z_pre_m'])
            bag_dir = tmp / 'logs' / 'bags' / bag_name
            samples = load_samples_from_bag(bag_dir)
            if not samples:
                raise RuntimeError(f'No samples loaded from {bag_dir}')

            series: List[Dict[str, float]] = []
            for s in samples:
                t_rel = float(s['t']) - t_hit
                if -pre_s <= t_rel <= post_s:
                    alt_m = -float(s['z_ned'])
                    dz_cm = (alt_m - z_pre) * 100.0
                    vz_up = -float(s['vz_ned'])
                    roll = float(s['roll_deg'])
                    pitch = float(s['pitch_deg'])
                    tilt_deg = math.hypot(roll, pitch)
                    rec = {
                        't_rel_s': round(t_rel, 4),
                        'alt_m': round(alt_m, 5),
                        'dz_cm': round(dz_cm, 3),
                        'vz_up_m_s': round(vz_up, 4),
                        'roll_deg': round(roll, 3),
                        'pitch_deg': round(pitch, 3),
                        'tilt_deg': round(tilt_deg, 3),
                    }
                    series.append(rec)
                    all_rows.append({'trial_id': item['trial_id'], 'mass_g': mass_g, **rec})
            by_mass[mass_g] = series

    out_csv.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = [
        'trial_id', 'mass_g', 't_rel_s', 'alt_m', 'dz_cm',
        'vz_up_m_s', 'roll_deg', 'pitch_deg', 'tilt_deg',
    ]
    with out_csv.open('w', encoding='utf-8', newline='') as f:
        w = csv.DictWriter(f, fieldnames=fieldnames)
        w.writeheader()
        w.writerows(all_rows)
    return by_mass


def load_cached_timeseries(csv_path: Path) -> Dict[int, List[Dict[str, float]]]:
    by_mass: Dict[int, List[Dict[str, float]]] = {}
    with csv_path.open('r', encoding='utf-8') as f:
        for r in csv.DictReader(f):
            m = int(float(r['mass_g']))
            by_mass.setdefault(m, []).append({
                't_rel_s': float(r['t_rel_s']),
                'alt_m': float(r['alt_m']),
                'dz_cm': float(r['dz_cm']),
                'vz_up_m_s': float(r['vz_up_m_s']),
                'roll_deg': float(r['roll_deg']),
                'pitch_deg': float(r['pitch_deg']),
                'tilt_deg': float(r['tilt_deg']),
            })
    return by_mass


def load_or_extract(summary_path: Path, archive_path: Path, cache_csv: Path):
    summary = json.loads(summary_path.read_text(encoding='utf-8'))
    if cache_csv.is_file():
        return summary, load_cached_timeseries(cache_csv)
    return summary, extract_timeseries(summary, archive_path, cache_csv)


def make_comparison_figure(
    noff_summary: List[Dict[str, object]],
    noff_ts: Dict[int, List[Dict[str, float]]],
    prop_summary: List[Dict[str, object]],
    prop_ts: Dict[int, List[Dict[str, float]]],
    out_prefix: Path,
) -> None:
    plt.rcParams.update({
        'font.family': 'DejaVu Sans',
        'font.size': 8.5,
        'axes.titlesize': 9.2,
        'axes.labelsize': 8.5,
        'legend.fontsize': 7.6,
        'xtick.labelsize': 8.0,
        'ytick.labelsize': 8.0,
        'axes.linewidth': 0.8,
        'grid.linewidth': 0.5,
        'grid.alpha': 0.35,
        'pdf.fonttype': 42,
        'ps.fonttype': 42,
    })

    colors = {97: '#1f77b4', 191: '#ff7f0e', 282: '#d62728'}

    fig, axes = plt.subplots(1, 3, figsize=(11.2, 3.35), dpi=300)
    fig.patch.set_facecolor('white')

    # --- Panel (a): Altitude response comparison (No-FF dashed vs Proposed solid) ---
    ax0 = axes[0]
    ax0.axvline(0.0, color='#444444', linestyle=':', linewidth=1.0)
    ax0.axhline(0.0, color='#888888', linestyle='-', linewidth=0.7, alpha=0.6)
    noff_map = {int(it['mass_g']): it for it in noff_summary}
    prop_map = {int(it['mass_g']): it for it in prop_summary}

    for m in (97, 191, 282):
        pts_n = noff_ts[m]
        ts_n = np.array([p['t_rel_s'] for p in pts_n])
        dz_n = np.array([p['dz_cm'] for p in pts_n])
        drop_n = float(noff_map[m]['drop_m']) * 100.0
        ax0.plot(ts_n, dz_n, color=colors[m], linestyle='--', linewidth=1.35, alpha=0.80,
                 label=f'{m} g No-FF (-{drop_n:.1f} cm)')

        pts_p = prop_ts[m]
        ts_p = np.array([p['t_rel_s'] for p in pts_p])
        dz_p = np.array([p['dz_cm'] for p in pts_p])
        drop_p = float(prop_map[m]['drop_m']) * 100.0
        ax0.plot(ts_p, dz_p, color=colors[m], linestyle='-', linewidth=1.9,
                 label=f'{m} g Proposed (-{drop_p:.1f} cm)')
        idx_min = int(np.argmin(dz_p))
        ax0.scatter([ts_p[idx_min]], [dz_p[idx_min]], color=colors[m], s=22, zorder=5)

    ax0.set_title('(a) Altitude Response $\\Delta z_B(t)$ (0.40 m)')
    ax0.set_xlabel('Time relative to impact $t - t_{\\mathrm{hit}}$ (s)')
    ax0.set_ylabel('$z_B(t) - z_{\\mathrm{pre}}$ (cm)')
    ax0.set_xlim(-0.7, 2.2)
    ax0.set_ylim(-10.0, 22.5)
    ax0.grid(True)
    ax0.legend(loc='upper left', ncol=2, fontsize=6.1, columnspacing=0.8,
               handlelength=1.8, frameon=True, framealpha=0.94, edgecolor='#cccccc')

    # --- Panel (b): Max sink reduction No-FF vs Proposed ---
    ax1 = axes[1]
    masses = [97, 191, 282]
    x = np.arange(len(masses))
    w = 0.34
    drops_n = [float(noff_map[m]['drop_m']) * 100.0 for m in masses]
    drops_p = [float(prop_map[m]['drop_m']) * 100.0 for m in masses]

    b1 = ax1.bar(x - w / 2, drops_n, width=w, color='#7f8c8d', edgecolor='#4d5656',
                 linewidth=0.7, label='No-FF (baseline)')
    b2 = ax1.bar(x + w / 2, drops_p, width=w, color='#1f77b4', edgecolor='#144a75',
                 linewidth=0.7, label='Proposed (admittance + FF)')

    for i, (bn, bp) in enumerate(zip(b1, b2)):
        hn, hp = bn.get_height(), bp.get_height()
        pct = (hn - hp) / hn * 100.0
        ax1.text(bn.get_x() + bn.get_width() / 2, hn + 0.22, f'{hn:.1f}',
                 ha='center', va='bottom', fontsize=7.6, color='#4d5656', fontweight='bold')
        ax1.text(bp.get_x() + bp.get_width() / 2, hp + 0.22, f'{hp:.1f}\n(-{pct:.0f}%)',
                 ha='center', va='bottom', fontsize=7.2, color='#144a75', fontweight='bold')

    ax1.set_title('(b) Max Sink $\\Delta z_{\\max}$ Comparison')
    ax1.set_xticks(x)
    ax1.set_xticklabels([f'{m} g' for m in masses])
    ax1.set_xlabel('Measured payload mass')
    ax1.set_ylabel('Max vertical sink (cm)')
    ax1.set_ylim(0, 10.6)
    ax1.grid(True, axis='y')
    ax1.legend(loc='upper left', frameon=True, framealpha=0.92, edgecolor='#cccccc')

    # --- Panel (c): Peak tilt comparison No-FF vs Proposed ---
    ax2 = axes[2]
    tilts_n = [float(noff_map[m]['max_tilt_deg']) for m in masses]
    tilts_p = [float(prop_map[m]['max_tilt_deg']) for m in masses]

    t1 = ax2.bar(x - w / 2, tilts_n, width=w, color='#7f8c8d', edgecolor='#4d5656',
                 linewidth=0.7, label='No-FF (baseline)')
    t2 = ax2.bar(x + w / 2, tilts_p, width=w, color='#d62728', edgecolor='#8c1919',
                 linewidth=0.7, alpha=0.90, label='Proposed (admittance + FF)')

    for bn, bp in zip(t1, t2):
        hn, hp = bn.get_height(), bp.get_height()
        ax2.text(bn.get_x() + bn.get_width() / 2, hn + 0.16, f'{hn:.2f}$^\\circ$',
                 ha='center', va='bottom', fontsize=7.3, color='#4d5656', fontweight='bold')
        ax2.text(bp.get_x() + bp.get_width() / 2, hp + 0.16, f'{hp:.2f}$^\\circ$',
                 ha='center', va='bottom', fontsize=7.3, color='#8c1919', fontweight='bold')

    ax2.set_title('(c) Peak Tilt $\\max\\sqrt{\\phi^2+\\theta^2}$ (6/6 Caught)')
    ax2.set_xticks(x)
    ax2.set_xticklabels([f'{m} g' for m in masses])
    ax2.set_xlabel('Measured payload mass')
    ax2.set_ylabel('Peak tilt angle (deg)')
    ax2.set_ylim(0, 8.2)
    ax2.grid(True, axis='y')
    ax2.legend(loc='upper left', frameon=True, framealpha=0.92, edgecolor='#cccccc')

    fig.tight_layout(pad=1.0, w_pad=1.4)
    out_prefix.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_prefix.with_suffix('.png'), dpi=300, bbox_inches='tight')
    fig.savefig(out_prefix.with_suffix('.pdf'), bbox_inches='tight')
    plt.close(fig)


def main() -> int:
    ap = argparse.ArgumentParser(description='Generate S6 solo Drone B No-FF vs Proposed real-flight figure.')
    ap.add_argument('--noff-summary', default=str(REPO_ROOT / 'report/s6_real/s6_noff_040m_summary.json'))
    ap.add_argument('--noff-archive', default=str(REPO_ROOT / 'report/s6_real/s6_noff_040m_archive_20261209.tar.gz'))
    ap.add_argument('--noff-cache', default=str(REPO_ROOT / 'report/s6_real/s6_noff_040m_timeseries.csv'))
    ap.add_argument('--prop-summary', default=str(REPO_ROOT / 'report/s6_real/s6_proposed_040m_summary.json'))
    ap.add_argument('--prop-archive', default=str(REPO_ROOT / 'report/s6_real/s6_proposed_040m_archive_20261209.tar.gz'))
    ap.add_argument('--prop-cache', default=str(REPO_ROOT / 'report/s6_real/s6_proposed_040m_timeseries.csv'))
    ap.add_argument('--out-prefix', default=str(REPO_ROOT / 'report/paper_figures/fig_real_s6_solo_b_catch'))
    args = ap.parse_args()

    noff_sum, noff_ts = load_or_extract(Path(args.noff_summary), Path(args.noff_archive), Path(args.noff_cache))
    prop_sum, prop_ts = load_or_extract(Path(args.prop_summary), Path(args.prop_archive), Path(args.prop_cache))
    make_comparison_figure(noff_sum, noff_ts, prop_sum, prop_ts, Path(args.out_prefix))
    print(f'Saved {args.out_prefix}.png and {args.out_prefix}.pdf')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
