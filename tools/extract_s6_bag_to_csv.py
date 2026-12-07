#!/usr/bin/env python3
"""extract_s6_bag_to_csv.py —— 将 B 机 S6 实飞 ros2 bag (.db3) 自动切片导出为 analyze_solo_flight.py CSV。

核心纯逻辑 `slice_catch_events()` 零 ROS 依赖，可在任意环境单测；
CLI 读取 ros2 bag 时在已 source ROS2 + px4_msgs 的 Jetson / Ubuntu 环境中运行：

  python3 tools/extract_s6_bag_to_csv.py \
    --bag logs/bags/20261207_xxx_s6_1_b_solo_noff \
    --masses 97,97,191,191,282,282 \
    --ff 0 \
    --out-csv report/s6_1_noff_trials.csv
"""
from __future__ import annotations

import argparse
import csv
import math
import sqlite3
import sys
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

G = 9.81


def quat_to_roll_pitch_deg(q: Sequence[float]) -> Tuple[float, float]:
    """Convert PX4 NED quaternion [w, x, y, z] to (roll_deg, pitch_deg)."""
    w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    return math.degrees(roll), math.degrees(pitch)


def detect_impact_times(
    samples: List[Dict[str, float]],
    imu_dev_thresh: float = 3.5,
    vz_thresh: float = 0.25,
    min_alt_m: float = 0.65,
    min_gap_s: float = 4.0,
) -> List[float]:
    """Detect payload net-impact timestamps from time-sorted hover samples.

    Each sample dict has keys: t, z_ned, vz_ned, imu_az_dev (optional), contact_flag (optional).
    """
    hits: List[float] = []
    last_hit = -1e18
    for s in samples:
        t = float(s['t'])
        alt_m = -float(s['z_ned'])
        if alt_m < min_alt_m:
            continue
        if t - last_hit < min_gap_s:
            continue
        triggered = (
            bool(s.get('contact_flag', False))
            or float(s.get('imu_az_dev', 0.0)) >= imu_dev_thresh
            or float(s.get('vz_ned', 0.0)) >= vz_thresh
        )
        if triggered:
            hits.append(t)
            last_hit = t
    return hits


def slice_catch_events(
    samples: List[Dict[str, float]],
    impact_times: Sequence[float],
    masses_g: Sequence[float],
    ff_enabled: bool,
    pre_s: float = 1.5,
    post_s: float = 3.0,
    prefix: str = 's6',
) -> List[Dict[str, object]]:
    """Slice continuous flight samples around each impact timestamp into analyze_solo_flight.py rows."""
    rows: List[Dict[str, object]] = []
    for idx, t_hit in enumerate(impact_times):
        mass_g = float(masses_g[idx]) if idx < len(masses_g) else (float(masses_g[-1]) if masses_g else 200.0)
        tid = f'{prefix}_{int(round(mass_g))}g_{"ff" if ff_enabled else "noff"}_{idx + 1}'
        t_lo = t_hit - pre_s
        t_hi = t_hit + post_s
        window = [s for s in samples if t_lo <= float(s['t']) <= t_hi]
        if not window:
            continue
        t0 = float(window[0]['t'])
        for s in window:
            t_rel = float(s['t']) - t0
            is_contact = abs(float(s['t']) - t_hit) <= 0.03
            rows.append({
                'trial_id': tid,
                'mass_g': round(mass_g, 1),
                'ff_enabled': 'true' if ff_enabled else 'false',
                't': round(t_rel, 4),
                'z_ned': round(float(s['z_ned']), 5),
                'vz_ned': round(float(s['vz_ned']), 5),
                'roll_deg': round(float(s.get('roll_deg', 0.0)), 3),
                'pitch_deg': round(float(s.get('pitch_deg', 0.0)), 3),
                'contact': '1' if is_contact else '0',
            })
    return rows


def _find_db3(bag_path: Path) -> Path:
    if bag_path.is_file() and bag_path.suffix == '.db3':
        return bag_path
    cands = sorted(bag_path.glob('*.db3'))
    if not cands:
        raise FileNotFoundError(f'No .db3 file found in {bag_path}')
    return cands[0]


def load_samples_from_bag(bag_path: Path) -> List[Dict[str, float]]:
    """Deserialize PX4 topics from a rosbag2 SQLite3 (.db3) recording."""
    from rclpy.serialization import deserialize_message
    from px4_msgs.msg import SensorCombined, VehicleAttitude, VehicleLocalPosition
    from std_msgs.msg import Bool as RosBool

    db_path = _find_db3(bag_path)
    conn = sqlite3.connect(str(db_path))
    cur = conn.cursor()
    topics = {row[0]: row[1] for row in cur.execute('SELECT id, name FROM topics').fetchall()}

    lpos_msgs: List[Tuple[float, float, float]] = []
    att_msgs: List[Tuple[float, float, float]] = []
    imu_msgs: List[Tuple[float, float]] = []
    contact_msgs: List[Tuple[float, bool]] = []

    for topic_id, ts_ns, raw in cur.execute('SELECT topic_id, timestamp, data FROM messages ORDER BY timestamp ASC'):
        name = topics.get(topic_id, '')
        t = ts_ns * 1e-9
        if name.endswith('/vehicle_local_position'):
            m = deserialize_message(raw, VehicleLocalPosition)
            if m.z_valid:
                lpos_msgs.append((t, float(m.z), float(m.vz)))
        elif name.endswith('/vehicle_attitude'):
            m = deserialize_message(raw, VehicleAttitude)
            r_deg, p_deg = quat_to_roll_pitch_deg(m.q)
            att_msgs.append((t, r_deg, p_deg))
        elif name.endswith('/sensor_combined'):
            m = deserialize_message(raw, SensorCombined)
            az = float(m.accelerometer_m_s2[2])
            imu_msgs.append((t, abs(az + G)))
        elif name == '/payload/contact':
            m = deserialize_message(raw, RosBool)
            if bool(m.data):
                contact_msgs.append((t, True))
    conn.close()

    if not lpos_msgs:
        return []

    t_base = lpos_msgs[0][0]
    ai = ii = ci = 0
    cur_r = cur_p = 0.0
    samples: List[Dict[str, float]] = []
    for t, z_ned, vz_ned in lpos_msgs:
        while ai + 1 < len(att_msgs) and att_msgs[ai + 1][0] <= t:
            ai += 1
        if ai < len(att_msgs):
            cur_r, cur_p = att_msgs[ai][1], att_msgs[ai][2]

        # Peak IMU deviation within [-0.03, +0.01] s of this lpos sample
        imu_peak = 0.0
        while ii < len(imu_msgs) and imu_msgs[ii][0] < t - 0.03:
            ii += 1
        j = ii
        while j < len(imu_msgs) and imu_msgs[j][0] <= t + 0.01:
            if imu_msgs[j][1] > imu_peak:
                imu_peak = imu_msgs[j][1]
            j += 1

        c_flag = False
        while ci < len(contact_msgs) and contact_msgs[ci][0] < t - 0.05:
            ci += 1
        if ci < len(contact_msgs) and contact_msgs[ci][0] <= t + 0.05:
            c_flag = True

        samples.append({
            't': t - t_base,
            'z_ned': z_ned,
            'vz_ned': vz_ned,
            'roll_deg': cur_r,
            'pitch_deg': cur_p,
            'imu_az_dev': imu_peak,
            'contact_flag': c_flag,
        })
    return samples


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(description='Extract S6 solo Drone B catch events from ros2 bag to CSV.')
    ap.add_argument('--bag', required=True, help='Path to rosbag2 directory or .db3 file')
    ap.add_argument('--masses', default='97,191,282', help='Comma-separated payload masses in grams for each detected catch')
    ap.add_argument('--ff', type=int, choices=(0, 1), default=0, help='1 if proposed admittance+FF was enabled, 0 for No-FF')
    ap.add_argument('--imu-thresh', type=float, default=3.5, help='IMU |az + g| impact threshold (m/s²)')
    ap.add_argument('--vz-thresh', type=float, default=0.25, help='Downward vz impact threshold (m/s)')
    ap.add_argument('--min-alt', type=float, default=0.65, help='Ignore impacts below this altitude (m)')
    ap.add_argument('--min-gap', type=float, default=4.0, help='Minimum separation between impacts (s)')
    ap.add_argument('--impact-times', default='', help='Optional manual comma-separated relative impact times (s)')
    ap.add_argument('--out-csv', required=True, help='Output CSV path for analyze_solo_flight.py')
    ap.add_argument('--prefix', default='s6', help='Trial ID prefix')
    args = ap.parse_args(argv)

    samples = load_samples_from_bag(Path(args.bag))
    if not samples:
        print('ERROR: no valid vehicle_local_position samples in bag', file=sys.stderr)
        return 1

    masses = [float(x.strip()) for x in args.masses.split(',') if x.strip()]
    if args.impact_times.strip():
        impacts = [float(x.strip()) for x in args.impact_times.split(',') if x.strip()]
    else:
        impacts = detect_impact_times(
            samples,
            imu_dev_thresh=args.imu_thresh,
            vz_thresh=args.vz_thresh,
            min_alt_m=args.min_alt,
            min_gap_s=args.min_gap,
        )

    print(f'Loaded {len(samples)} samples (duration={samples[-1]["t"]:.1f}s), detected {len(impacts)} impact(s): {[round(x, 2) for x in impacts]}')
    rows = slice_catch_events(samples, impacts, masses, ff_enabled=bool(args.ff), prefix=args.prefix)
    out = Path(args.out_csv)
    out.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = ['trial_id', 'mass_g', 'ff_enabled', 't', 'z_ned', 'vz_ned', 'roll_deg', 'pitch_deg', 'contact']
    with out.open('w', encoding='utf-8', newline='') as f:
        w = csv.DictWriter(f, fieldnames=fieldnames)
        w.writeheader()
        w.writerows(rows)
    print(f'Wrote {len(rows)} rows across {len(impacts)} trials to {out}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
