#!/usr/bin/env python3
"""calibrate_b_hover_thrust.py —— 读取/标定 B 机空载悬停油门 MPC_THR_HOVER。

安全设计：
  - 默认纯只读，绝不自动改写飞控参数；
  - 仅在显式传入 `--apply` 且值落在安全区间 [0.15, 0.70] 且 > MPC_THR_MIN + 0.05 时，
    才通过 MAVLink 写入 `MPC_THR_HOVER` 并回读验证。

典型用法（在 B 机 Jetson 上执行）：
  1) 仅查看飞控当前 MPC_THR_HOVER 与 MPC_THR_MIN：
     python3 tools/calibrate_b_hover_thrust.py --read-fcu
  2) 从一次空载悬停 rosbag 自动统计真实悬停油门并给出建议：
     python3 tools/calibrate_b_hover_thrust.py --from-bag logs/bags/<bag_dir>
  3) 在 B 机空载悬停时实时监听 8 秒统计 hover_thrust_estimate：
     python3 tools/calibrate_b_hover_thrust.py --live --seconds 8
  4) 确认无误后将实测值写入飞控并回读验证：
     python3 tools/calibrate_b_hover_thrust.py --apply --value 0.465
"""
from __future__ import annotations

import argparse
import json
import math
import sqlite3
import statistics
import sys
import time
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple


def summarize_hover_thrust(
    samples: Sequence[Dict[str, float]],
    min_alt_m: float = 0.25,
    max_abs_vz: float = 0.15,
    min_valid_samples: int = 10,
) -> Dict[str, object]:
    """Filter steady-hover thrust estimates and compute robust statistics (pure Python, zero ROS)."""
    vals: List[float] = []
    for s in samples:
        ht = float(s.get('hover_thrust', float('nan')))
        if not math.isfinite(ht) or not (0.10 <= ht <= 0.85):
            continue
        if 'valid' in s and not bool(s['valid']):
            continue
        if 'alt_m' in s and float(s['alt_m']) < min_alt_m:
            continue
        if 'vz_ned' in s and abs(float(s['vz_ned'])) > max_abs_vz:
            continue
        vals.append(ht)

    if len(vals) < min_valid_samples:
        return {
            'ok': False,
            'count': len(vals),
            'reason': f'valid steady-hover samples {len(vals)} < {min_valid_samples}',
        }

    med = statistics.median(vals)
    mean = statistics.fmean(vals)
    std = statistics.pstdev(vals) if len(vals) > 1 else 0.0
    vals_sorted = sorted(vals)
    p10 = vals_sorted[int(0.10 * (len(vals_sorted) - 1))]
    p90 = vals_sorted[int(0.90 * (len(vals_sorted) - 1))]
    rec = round(med, 3)
    return {
        'ok': True,
        'count': len(vals),
        'median': round(med, 4),
        'mean': round(mean, 4),
        'std': round(std, 4),
        'p10': round(p10, 4),
        'p90': round(p90, 4),
        'recommended_mpc_thr_hover': rec,
    }


def validate_hover_thrust_write(
    value: float,
    mpc_thr_min: Optional[float] = None,
    lo: float = 0.15,
    hi: float = 0.70,
    min_margin: float = 0.05,
) -> Tuple[bool, str]:
    """Safety guard before writing MPC_THR_HOVER to PX4."""
    if not math.isfinite(value):
        return False, 'value is not finite'
    if not (lo <= value <= hi):
        return False, f'value {value:.3f} outside safe range [{lo:.2f}, {hi:.2f}]'
    if mpc_thr_min is not None and value < mpc_thr_min + min_margin:
        return False, f'value {value:.3f} too close to MPC_THR_MIN={mpc_thr_min:.3f} (need +{min_margin:.2f})'
    return True, 'ok'


def _find_db3(bag_path: Path) -> Path:
    if bag_path.is_file() and bag_path.suffix == '.db3':
        return bag_path
    cands = sorted(bag_path.glob('*.db3'))
    if not cands:
        raise FileNotFoundError(f'No .db3 file found in {bag_path}')
    return cands[0]


def load_hover_samples_from_bag(bag_path: Path) -> List[Dict[str, float]]:
    """Read hover_thrust_estimate + vehicle_local_position from a rosbag2 .db3."""
    from rclpy.serialization import deserialize_message
    from px4_msgs.msg import HoverThrustEstimate, VehicleLocalPosition

    db_path = _find_db3(bag_path)
    conn = sqlite3.connect(str(db_path))
    cur = conn.cursor()
    topics = {row[0]: row[1] for row in cur.execute('SELECT id, name FROM topics').fetchall()}

    lpos: List[Tuple[float, float, float]] = []
    ht_msgs: List[Tuple[float, float, bool]] = []
    for topic_id, ts_ns, raw in cur.execute('SELECT topic_id, timestamp, data FROM messages ORDER BY timestamp ASC'):
        name = topics.get(topic_id, '')
        t = ts_ns * 1e-9
        if name.endswith('/vehicle_local_position'):
            m = deserialize_message(raw, VehicleLocalPosition)
            if m.z_valid:
                lpos.append((t, -float(m.z), float(m.vz)))
        elif name.endswith('/hover_thrust_estimate'):
            m = deserialize_message(raw, HoverThrustEstimate)
            ht_msgs.append((t, float(m.hover_thrust), bool(getattr(m, 'valid', True))))
    conn.close()

    if not ht_msgs:
        return []

    li = 0
    out: List[Dict[str, float]] = []
    for t, ht, valid in ht_msgs:
        while li + 1 < len(lpos) and lpos[li + 1][0] <= t:
            li += 1
        rec: Dict[str, float] = {'hover_thrust': ht, 'valid': 1.0 if valid else 0.0}
        if lpos and abs(lpos[li][0] - t) <= 0.5:
            rec['alt_m'] = lpos[li][1]
            rec['vz_ned'] = lpos[li][2]
        out.append(rec)
    return out


def listen_live_hover_samples(seconds: float = 8.0, ns: str = '/px4_1/fmu/out') -> List[Dict[str, float]]:
    """Listen to live PX4 hover_thrust_estimate and vehicle_local_position over ROS2."""
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from px4_msgs.msg import HoverThrustEstimate, VehicleLocalPosition

    qos = QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        history=HistoryPolicy.KEEP_LAST,
        depth=10,
    )
    samples: List[Dict[str, float]] = []
    state = {'alt_m': 0.0, 'vz_ned': 0.0, 'has_lpos': False}

    rclpy.init()
    node = Node('s6_hover_thrust_probe')

    def _on_lpos(msg: VehicleLocalPosition) -> None:
        if msg.z_valid:
            state['alt_m'] = -float(msg.z)
            state['vz_ned'] = float(msg.vz)
            state['has_lpos'] = True

    def _on_ht(msg: HoverThrustEstimate) -> None:
        rec: Dict[str, float] = {
            'hover_thrust': float(msg.hover_thrust),
            'valid': 1.0 if bool(getattr(msg, 'valid', True)) else 0.0,
        }
        if state['has_lpos']:
            rec['alt_m'] = state['alt_m']
            rec['vz_ned'] = state['vz_ned']
        samples.append(rec)

    node.create_subscription(VehicleLocalPosition, f'{ns}/vehicle_local_position', _on_lpos, qos)
    node.create_subscription(HoverThrustEstimate, f'{ns}/hover_thrust_estimate', _on_ht, qos)

    t_end = time.monotonic() + max(1.0, float(seconds))
    try:
        while time.monotonic() < t_end and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return samples


def read_fcu_params(mavlink_url: str, names: Sequence[str], timeout_s: float = 4.0) -> Dict[str, float]:
    """Read selected float parameters from PX4 via MAVLink."""
    from pymavlink import mavutil

    if mavlink_url.startswith('serial:'):
        parts = mavlink_url.split(':')
        conn = mavutil.mavlink_connection(parts[1], baud=int(parts[2]) if len(parts) > 2 else 57600)
    else:
        conn = mavutil.mavlink_connection(mavlink_url)

    conn.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
    hb = conn.wait_heartbeat(timeout=timeout_s)
    if hb is None:
        raise RuntimeError(f'No MAVLink heartbeat on {mavlink_url}')

    found: Dict[str, float] = {}
    for pname in names:
        conn.mav.param_request_read_send(
            conn.target_system, conn.target_component, pname.encode('ascii'), -1
        )
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline and len(found) < len(names):
        msg = conn.recv_match(type='PARAM_VALUE', blocking=True, timeout=0.25)
        if msg is None:
            continue
        pid = msg.param_id.decode('ascii', errors='ignore').rstrip('\x00') if isinstance(msg.param_id, bytes) else str(msg.param_id).rstrip('\x00')
        if pid in names:
            found[pid] = float(msg.param_value)
    conn.close()
    return found


def write_fcu_hover_thrust(mavlink_url: str, value: float, timeout_s: float = 4.0) -> float:
    """Write MPC_THR_HOVER via MAVLink and verify readback."""
    from pymavlink import mavutil

    if mavlink_url.startswith('serial:'):
        parts = mavlink_url.split(':')
        conn = mavutil.mavlink_connection(parts[1], baud=int(parts[2]) if len(parts) > 2 else 57600)
    else:
        conn = mavutil.mavlink_connection(mavlink_url)

    conn.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
    hb = conn.wait_heartbeat(timeout=timeout_s)
    if hb is None:
        raise RuntimeError(f'No MAVLink heartbeat on {mavlink_url}')

    conn.mav.param_set_send(
        conn.target_system,
        conn.target_component,
        b'MPC_THR_HOVER',
        float(value),
        mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
    )
    deadline = time.monotonic() + timeout_s
    readback = None
    while time.monotonic() < deadline:
        msg = conn.recv_match(type='PARAM_VALUE', blocking=True, timeout=0.25)
        if msg is None:
            continue
        pid = msg.param_id.decode('ascii', errors='ignore').rstrip('\x00') if isinstance(msg.param_id, bytes) else str(msg.param_id).rstrip('\x00')
        if pid == 'MPC_THR_HOVER':
            readback = float(msg.param_value)
            break
    conn.close()
    if readback is None or abs(readback - value) > 0.005:
        raise RuntimeError(f'MPC_THR_HOVER write verification failed: set={value:.4f}, readback={readback}')
    return readback


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(description='Read/calibrate Drone B MPC_THR_HOVER from hover_thrust_estimate.')
    ap.add_argument('--from-bag', default='', help='Extract hover_thrust_estimate from a rosbag2 directory/.db3')
    ap.add_argument('--live', action='store_true', help='Listen to live /px4_1/fmu/out/hover_thrust_estimate')
    ap.add_argument('--seconds', type=float, default=8.0, help='Live listen duration (s)')
    ap.add_argument('--min-alt', type=float, default=0.25, help='Minimum hover altitude filter (m)')
    ap.add_argument('--read-fcu', action='store_true', help='Read current MPC_THR_HOVER & MPC_THR_MIN via MAVLink')
    ap.add_argument('--mavlink', default='udpout:127.0.0.1:14550', help='MAVLink endpoint on Drone B')
    ap.add_argument('--apply', action='store_true', help='Explicitly write MPC_THR_HOVER to PX4')
    ap.add_argument('--value', type=float, default=float('nan'), help='Explicit MPC_THR_HOVER value to write with --apply')
    args = ap.parse_args(argv)

    summary: Optional[Dict[str, object]] = None
    if args.from_bag:
        samples = load_hover_samples_from_bag(Path(args.from_bag))
        summary = summarize_hover_thrust(samples, min_alt_m=args.min_alt)
        if summary['ok']:
            print(
                f"[HOVER_THRUST] bag={args.from_bag} n={summary['count']} "
                f"median={summary['median']:.4f} mean={summary['mean']:.4f} std={summary['std']:.4f} "
                f"-> 建议 MPC_THR_HOVER={summary['recommended_mpc_thr_hover']:.3f}"
            )
        else:
            print(f"[HOVER_THRUST] bag={args.from_bag}: 无足够稳悬 hover_thrust_estimate 样本 ({summary['reason']})")
    elif args.live:
        print(f"[HOVER_THRUST] 监听实时 /px4_1/fmu/out/hover_thrust_estimate ({args.seconds:.1f}s)...")
        samples = listen_live_hover_samples(seconds=args.seconds)
        summary = summarize_hover_thrust(samples, min_alt_m=args.min_alt)
        print(json.dumps(summary, ensure_ascii=False, indent=2))

    fcu_params: Dict[str, float] = {}
    if args.read_fcu or args.apply:
        fcu_params = read_fcu_params(args.mavlink, ['MPC_THR_HOVER', 'MPC_THR_MIN'])
        print(
            f"[FCU] 当前参数 ({args.mavlink}): "
            f"MPC_THR_HOVER={fcu_params.get('MPC_THR_HOVER', float('nan')):.4f}, "
            f"MPC_THR_MIN={fcu_params.get('MPC_THR_MIN', float('nan')):.4f}"
        )

    if args.apply:
        target = args.value
        if not math.isfinite(target):
            if summary and summary.get('ok'):
                target = float(summary['recommended_mpc_thr_hover'])
            else:
                print('ERROR: --apply 必须提供 --value <val> 或结合有效 --from-bag/--live 样本。', file=sys.stderr)
                return 2
        ok, msg = validate_hover_thrust_write(target, mpc_thr_min=fcu_params.get('MPC_THR_MIN'))
        if not ok:
            print(f'ERROR: 安全门禁拦截写入 MPC_THR_HOVER: {msg}', file=sys.stderr)
            return 3
        rb = write_fcu_hover_thrust(args.mavlink, target)
        print(f'[FCU] 已成功写入并回读核验 MPC_THR_HOVER={rb:.4f}')

    return 0


if __name__ == '__main__':
    raise SystemExit(main())
