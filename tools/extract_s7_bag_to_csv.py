#!/usr/bin/env python3
"""extract_s7_bag_to_csv.py —— 将 A 机 S7 实飞 ros2 bag (.db3) 自动解包为 analyze_solo_flight.py CSV 与标定摘要。

核心纯逻辑 `extract_s7_records()` 零 ROS 依赖，可在任意环境单测；
CLI 读取 ros2 bag 时在已 source ROS2 的 Jetson / Ubuntu 环境中运行：

  python3 tools/extract_s7_bag_to_csv.py \
    --bag logs/bags/20261210_xxx_s7_proposed_hover_191g \
    --mass-g 191 --ff 1 --trial-id s7_proposed_191g \
    --out-csv report/s7_real/s7_191g.csv \
    --out-snapshot report/s7_real/s7_191g_snapshot.json
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sqlite3
import statistics
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple


CSV_FIELDS = [
    'trial_id',
    't',
    'm_true_kg',
    'm_hat_kg',
    'z_ned',
    'pitch_deg',
    'roll_deg',
    'vx_ned',
    'vy_ned',
    'vz_ned',
    'thrust_u',
    'hover_thr_est',
    'released',
    'ff_enabled',
    'phase',
]


def extract_s7_records(
    state_samples: List[Tuple[float, Dict[str, Any]]],
    mass_g: float,
    ff_enabled: int,
    trial_id: str,
    min_alt_m: float = 0.25,
) -> Tuple[List[Dict[str, Any]], Dict[str, Any]]:
    """将按时间排序的 (t_sec, /drone_a/s7_state dict) 序列切片为标准 CSV 行与摘要（含空载油门标定与脱扣快照）。"""
    if not state_samples:
        return [], {'trial_id': trial_id, 'n_rows': 0}

    ordered = sorted(state_samples, key=lambda x: x[0])
    # 选取进入空中（alt >= min_alt_m）且已开始 RLS 或稳悬后的有效飞行段
    airborne = [
        (t, d)
        for t, d in ordered
        if float(d.get('alt_m', -float(d.get('z_ned', 0.0)))) >= min_alt_m
        and str(d.get('phase', '')) not in ('WAIT_POSE', 'LAND')
    ]
    use_samples = airborne if airborne else ordered
    t0 = float(use_samples[0][0])
    m_true_kg = max(0.0, float(mass_g) / 1000.0)

    rows: List[Dict[str, Any]] = []
    hover_u_vals: List[float] = []
    hover_est_vals: List[float] = []
    hover_p_vals: List[float] = []
    release_snapshot: Optional[Dict[str, Any]] = None

    for t_abs, d in use_samples:
        t_rel = round(float(t_abs) - t0, 4)
        phase = str(d.get('phase', ''))
        released = 1 if bool(d.get('released', False)) else 0
        u_cmd = d.get('thrust_u')
        u_est = d.get('hover_thr_est')
        p_w = d.get('batt_power_w')

        if phase in ('HOVER_READY', 'RELEASE_WAIT') and not released:
            if u_cmd is not None and math.isfinite(float(u_cmd)) and float(u_cmd) > 0.05:
                hover_u_vals.append(float(u_cmd))
            if u_est is not None and math.isfinite(float(u_est)) and float(u_est) > 0.05:
                hover_est_vals.append(float(u_est))
            if p_w is not None and math.isfinite(float(p_w)) and float(p_w) > 50.0:
                hover_p_vals.append(float(p_w))

        if release_snapshot is None and isinstance(d.get('release_snapshot'), dict):
            release_snapshot = dict(d['release_snapshot'])

        rows.append({
            'trial_id': trial_id,
            't': t_rel,
            'm_true_kg': round(m_true_kg, 4),
            'm_hat_kg': round(float(d.get('m_hat_kg', 0.0)), 4),
            'z_ned': round(float(d.get('z_ned', -float(d.get('alt_m', 0.0)))), 4),
            'pitch_deg': round(float(d.get('pitch_deg', 0.0)), 3),
            'roll_deg': round(float(d.get('roll_deg', 0.0)), 3),
            'vx_ned': round(float(d.get('vx_ned', 0.0)), 4),
            'vy_ned': round(float(d.get('vy_ned', 0.0)), 4),
            'vz_ned': round(float(d.get('vz_ned', 0.0)), 4),
            'thrust_u': '' if u_cmd is None else round(float(u_cmd), 4),
            'hover_thr_est': '' if u_est is None else round(float(u_est), 4),
            'released': released,
            'ff_enabled': 1 if int(ff_enabled) else 0,
            'phase': phase,
        })

    summary: Dict[str, Any] = {
        'trial_id': trial_id,
        'mass_g': float(mass_g),
        'ff_enabled': bool(int(ff_enabled)),
        'n_rows': len(rows),
        'duration_s': round(rows[-1]['t'] - rows[0]['t'], 3) if rows else 0.0,
        'hover_thrust_u_mean': round(statistics.mean(hover_u_vals), 4) if hover_u_vals else None,
        'hover_thrust_u_median': round(statistics.median(hover_u_vals), 4) if hover_u_vals else None,
        'hover_thrust_u_std': round(statistics.pstdev(hover_u_vals), 4) if len(hover_u_vals) > 1 else None,
        'hover_thr_est_median': round(statistics.median(hover_est_vals), 4) if hover_est_vals else None,
        'hover_power_w_median': round(statistics.median(hover_p_vals), 2) if hover_p_vals else None,
        'hover_power_w_std': round(statistics.pstdev(hover_p_vals), 2) if len(hover_p_vals) > 1 else None,
        'n_hover_samples': max(len(hover_u_vals), len(hover_p_vals)),
        'release_snapshot': release_snapshot,
    }
    return rows, summary


def _read_s7_state_from_bag(bag_dir: Path) -> List[Tuple[float, Dict[str, Any]]]:
    """从 ros2 bag sqlite3 (.db3) 读取 `/drone_a/s7_state` JSON 序列。"""
    db_files = sorted(bag_dir.glob('*.db3'))
    if not db_files:
        raise FileNotFoundError(f'No .db3 file found in {bag_dir}')

    from rclpy.serialization import deserialize_message
    from std_msgs.msg import String

    samples: List[Tuple[float, Dict[str, Any]]] = []
    for db in db_files:
        conn = sqlite3.connect(str(db))
        try:
            cur = conn.cursor()
            cur.execute("SELECT id FROM topics WHERE name = '/drone_a/s7_state'")
            row = cur.fetchone()
            if row is None:
                continue
            tid = int(row[0])
            cur.execute(
                'SELECT timestamp, data FROM messages WHERE topic_id = ? ORDER BY timestamp ASC',
                (tid,),
            )
            for ts_ns, raw in cur.fetchall():
                msg = deserialize_message(raw, String)
                try:
                    data = json.loads(msg.data)
                    samples.append((float(ts_ns) * 1e-9, data))
                except json.JSONDecodeError:
                    continue
        finally:
            conn.close()
    return samples


def write_csv(rows: List[Dict[str, Any]], out_csv: Path) -> None:
    out_csv.parent.mkdir(parents=True, exist_ok=True)
    with out_csv.open('w', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=CSV_FIELDS)
        writer.writeheader()
        writer.writerows(rows)


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description='Extract S7 solo-A ros2 bag to CSV & calibration snapshot')
    parser.add_argument('--bag', type=Path, required=True, help='Path to ros2 bag directory')
    parser.add_argument('--mass-g', type=float, required=True, help='True payload mass in grams (0 for empty hover)')
    parser.add_argument('--ff', type=int, default=1, choices=[0, 1], help='1=proposed FF enabled, 0=noff')
    parser.add_argument('--trial-id', type=str, default='s7_trial', help='Trial identifier')
    parser.add_argument('--min-alt-m', type=float, default=0.25, help='Minimum airborne altitude filter (m)')
    parser.add_argument('--out-csv', type=Path, required=True, help='Output CSV path for analyze_solo_flight.py')
    parser.add_argument('--out-snapshot', type=Path, default=None, help='Optional summary/snapshot JSON path')
    args = parser.parse_args(argv)

    samples = _read_s7_state_from_bag(args.bag)
    rows, summary = extract_s7_records(
        samples,
        mass_g=args.mass_g,
        ff_enabled=args.ff,
        trial_id=args.trial_id,
        min_alt_m=args.min_alt_m,
    )
    write_csv(rows, args.out_csv)
    if args.out_snapshot is not None:
        args.out_snapshot.parent.mkdir(parents=True, exist_ok=True)
        args.out_snapshot.write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding='utf-8')

    print(json.dumps(summary, indent=2, ensure_ascii=False))
    return 0


if __name__ == '__main__':
    sys.exit(main())
