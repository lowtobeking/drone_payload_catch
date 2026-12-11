#!/usr/bin/env python3
"""compute_aero_drop_offset.py —— S7 下洗流离线真值偏移计算脚本（零 ROS 依赖，严禁进机载控制回路）。

核心物理公式（严格保持 NED 坐标系与带符号 2D 向量，供 `tools/fit_aero_table.py` 正交分解）：
  1. 动捕世界系 → 实验室固定 NED 坐标系（来自 `config/mocap_a.solo_flight.yaml`）：
       x_ned = y_mocap,  y_ned = x_mocap,  z_ned = -z_mocap
  2. 由载荷脱扣高度 z_rel_ned 与首次触地高度 z_land_ned 计算真实下落高度与自由落体时间：
       Δh = z_land_ned - z_rel_ned  (> 0, NED +z 向下)
       t_fall = sqrt(2 * Δh / g)
  3. 扣除纯惯性弹道水平前冲，保留带正负号的二维气动偏移向量 (dx_m, dy_m)：
       dx_m = x_land_ned - (x_a_ned + vx_a_ned * t_fall)
       dy_m = y_land_ned - (y_a_ned + vy_a_ned * t_fall)
  4. 自动检测载荷首次触地帧（防止物块在软垫上滚动引入假偏移），并将标准行
     `mass_kg,vx_mps,vy_mps,dx_m,dy_m` 追加写入 CSV，直接对接 `tools/fit_aero_table.py`。

用法示例：
  # 方式 1：从动捕导出的 payload 轨迹 CSV + S7 脱扣快照 JSON 自动计算并追加样本
  python3 tools/compute_aero_drop_offset.py from-mocap-csv \
    --snapshot report/s7_real/20261210_xxx_snapshot.json \
    --payload-csv report/s7_real/payload_drop_01.csv \
    --mass-g 97 \
    --out-csv report/s7_real/aero_drop_samples.csv

  # 方式 2：已知单次落地动捕坐标 (x_mocap, y_mocap, z_mocap) + S7 快照自动计算并追加
  python3 tools/compute_aero_drop_offset.py from-coords \
    --snapshot report/s7_real/20261210_xxx_snapshot.json \
    --land-xyz 0.12 -0.05 0.04 \
    --mass-g 97 \
    --out-csv report/s7_real/aero_drop_samples.csv
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

G = 9.81

# 实验室已标定 world_to_local（见 config/mocap_a.solo_flight.yaml）:
# x_ned = y_mocap, y_ned = x_mocap, z_ned = -z_mocap
DEFAULT_WORLD_TO_LOCAL = (
    (0.0, 1.0, 0.0),
    (1.0, 0.0, 0.0),
    (0.0, 0.0, -1.0),
)

AERO_CSV_FIELDS = ['mass_kg', 'vx_mps', 'vy_mps', 'dx_m', 'dy_m']


def mocap_to_ned(
    xyz_mocap: Sequence[float],
    world_to_local: Sequence[Sequence[float]] = DEFAULT_WORLD_TO_LOCAL,
) -> Tuple[float, float, float]:
    """将动捕世界坐标 (x, y, z) 转换为实验室固定 NED 坐标 (x_ned, y_ned, z_ned)。"""
    x, y, z = float(xyz_mocap[0]), float(xyz_mocap[1]), float(xyz_mocap[2])
    r = world_to_local
    return (
        r[0][0] * x + r[0][1] * y + r[0][2] * z,
        r[1][0] * x + r[1][1] * y + r[1][2] * z,
        r[2][0] * x + r[2][1] * y + r[2][2] * z,
    )


def detect_first_touchdown(
    traj_ned: Sequence[Tuple[float, float, float, float]],
    ground_tol_m: float = 0.04,
    vz_stop_thresh: float = 0.35,
) -> Dict[str, float]:
    """从按时间排序的载荷 NED 轨迹 [(t, x_ned, y_ned, z_ned), ...] 自动提取脱扣前高度与首次触地点。

    NED 坐标系下 z 向下为正：空中 z 较小（负值），地面 z 最大（接近 0）。
    先取轨迹后半段的稳态最大 z_ned 作为地面基准 z_ground，再从开始下坠后找到
    **首次到达 z_ground - ground_tol_m 且垂向速度急剧衰减（或到达首个局部极值）的帧**，
    以排除物块触垫后翻滚产生的假水平位移。
    """
    if len(traj_ned) < 3:
        raise ValueError('payload trajectory requires at least 3 samples')

    ordered = sorted(traj_ned, key=lambda p: p[0])
    # 空中起始高度（取前 15% 帧的中位 z_ned）
    n_head = max(1, len(ordered) // 6)
    z_rel_ned = sorted(p[3] for p in ordered[:n_head])[n_head // 2]

    # 落地稳态高度（取最大 10% 帧的中位 z_ned，在 NED 中越靠近地面 z 越大）
    zs_desc = sorted((p[3] for p in ordered), reverse=True)
    n_tail = max(1, len(ordered) // 10)
    z_ground = zs_desc[n_tail // 2]

    if (z_ground - z_rel_ned) < 0.15:
        raise ValueError(
            f'insufficient drop height detected: z_rel_ned={z_rel_ned:.3f}, z_ground={z_ground:.3f}'
        )

    # 找到进入明显下落段后的首个触地帧
    z_fall_start = z_rel_ned + 0.10 * (z_ground - z_rel_ned)
    falling = False
    touch_idx: Optional[int] = None
    for i in range(1, len(ordered)):
        t_prev, _, _, z_prev = ordered[i - 1]
        t_cur, x_cur, y_cur, z_cur = ordered[i]
        dt = max(1e-4, t_cur - t_prev)
        vz = (z_cur - z_prev) / dt  # NED +z 向下为正
        if z_cur >= z_fall_start and vz > 0.3:
            falling = True
        if falling and z_cur >= (z_ground - ground_tol_m):
            # 取首次触地这一帧，或者下一帧速度已骤降/反转的极值点
            if i + 1 < len(ordered):
                dt_next = max(1e-4, ordered[i + 1][0] - t_cur)
                vz_next = (ordered[i + 1][3] - z_cur) / dt_next
                if vz_next <= vz_stop_thresh or ordered[i + 1][3] <= z_cur:
                    touch_idx = i
                    break
            else:
                touch_idx = i
                break

    if touch_idx is None:
        # 兜底：取首次跨过 z_ground - ground_tol_m 的帧
        for i, p in enumerate(ordered):
            if p[3] >= (z_ground - ground_tol_m):
                touch_idx = i
                break
    if touch_idx is None:
        touch_idx = len(ordered) - 1

    t_land, x_land, y_land, z_land = ordered[touch_idx]
    return {
        't_land': float(t_land),
        'z_rel_ned': float(z_rel_ned),
        'x_land_ned': float(x_land),
        'y_land_ned': float(y_land),
        'z_land_ned': float(z_land),
    }


def compute_signed_aero_offset(
    a_pos_rel_ned: Sequence[float],
    a_vel_rel_ned: Sequence[float],
    land_pos_ned: Sequence[float],
    mass_g: float,
    payload_z_rel_ned: Optional[float] = None,
    gripper_z_offset_m: float = 0.12,
    g: float = G,
) -> Dict[str, float]:
    """计算严格带符号的 2D 下洗流偏移向量 (dx_m, dy_m)（NED 坐标系）。

    参数：
      a_pos_rel_ned     : 脱扣时刻 A 机飞控/刚体 NED 坐标 [x, y, z] (m)
      a_vel_rel_ned     : 脱扣时刻 A 机 NED 速度 [vx, vy, vz] (m/s)
      land_pos_ned      : 物块首次触地 NED 坐标 [x, y, z] (m)
      mass_g            : 真实载荷质量 (g)
      payload_z_rel_ned : 脱扣时刻物块自身 NED z（若未提供，则取 a_pos_rel_ned[2] + gripper_z_offset_m）
      gripper_z_offset_m: 机械爪挂点在 A 机原点下方偏置 (m, NED +z 为向下)
    """
    xa, ya, za = float(a_pos_rel_ned[0]), float(a_pos_rel_ned[1]), float(a_pos_rel_ned[2])
    vxa, vya = float(a_vel_rel_ned[0]), float(a_vel_rel_ned[1])
    xl, yl, zl = float(land_pos_ned[0]), float(land_pos_ned[1]), float(land_pos_ned[2])

    z_rel = float(payload_z_rel_ned) if payload_z_rel_ned is not None else (za + float(gripper_z_offset_m))
    drop_h = zl - z_rel  # NED +z 向下，故落点 z 大于脱扣点 z
    if drop_h <= 0.05:
        raise ValueError(f'invalid drop height Δh={drop_h:.3f}m (z_rel={z_rel:.3f}, z_land={zl:.3f})')

    t_fall = math.sqrt(2.0 * drop_h / float(g))
    x_ballistic = xa + vxa * t_fall
    y_ballistic = ya + vya * t_fall
    dx_m = xl - x_ballistic
    dy_m = yl - y_ballistic

    return {
        'mass_kg': round(float(mass_g) / 1000.0, 4),
        'vx_mps': round(vxa, 4),
        'vy_mps': round(vya, 4),
        'dx_m': round(dx_m, 5),
        'dy_m': round(dy_m, 5),
        'drop_height_m': round(drop_h, 4),
        't_fall_s': round(t_fall, 4),
        'ballistic_x_ned': round(x_ballistic, 4),
        'ballistic_y_ned': round(y_ballistic, 4),
        'offset_norm_m': round(math.hypot(dx_m, dy_m), 5),
    }


def _load_snapshot(path: Path) -> Tuple[Tuple[float, float, float], Tuple[float, float, float]]:
    data = json.loads(path.read_text(encoding='utf-8'))
    snap = data.get('release_snapshot') if isinstance(data.get('release_snapshot'), dict) else data
    if not isinstance(snap, dict) or 'x_ned' not in snap:
        raise ValueError(f'snapshot missing release_snapshot/x_ned: {path}')
    pos = (float(snap['x_ned']), float(snap['y_ned']), float(snap['z_ned']))
    vel = (float(snap.get('vx_ned', 0.0)), float(snap.get('vy_ned', 0.0)), float(snap.get('vz_ned', 0.0)))
    return pos, vel


def _read_payload_csv(path: Path, already_ned: bool = False) -> List[Tuple[float, float, float, float]]:
    """读取载荷轨迹 CSV，自动兼容常见列名 (t/time, x/y/z 或 x_ned/y_ned/z_ned)。"""
    traj: List[Tuple[float, float, float, float]] = []
    with path.open('r', encoding='utf-8') as f:
        reader = csv.DictReader(f)
        for idx, row in enumerate(reader):
            t_val = row.get('t') or row.get('time') or row.get('timestamp') or str(idx * 0.01)
            if 'x_ned' in row and 'y_ned' in row and 'z_ned' in row:
                x, y, z = float(row['x_ned']), float(row['y_ned']), float(row['z_ned'])
            else:
                xm = float(row.get('x') or row.get('x_m') or row.get('pos_x') or 0.0)
                ym = float(row.get('y') or row.get('y_m') or row.get('pos_y') or 0.0)
                zm = float(row.get('z') or row.get('z_m') or row.get('pos_z') or 0.0)
                x, y, z = (xm, ym, zm) if already_ned else mocap_to_ned((xm, ym, zm))
            traj.append((float(t_val), x, y, z))
    return traj


def append_aero_sample(out_csv: Path, record: Dict[str, float]) -> None:
    out_csv.parent.mkdir(parents=True, exist_ok=True)
    need_header = not out_csv.exists() or out_csv.stat().st_size == 0
    with out_csv.open('a', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=AERO_CSV_FIELDS)
        if need_header:
            writer.writeheader()
        writer.writerow({k: record[k] for k in AERO_CSV_FIELDS})


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description='Compute signed 2D NED aero drop offset for fit_aero_table.py')
    sub = parser.add_subparsers(dest='cmd', required=True)

    p_csv = sub.add_parser('from-mocap-csv', help='Detect first touchdown from payload mocap CSV + S7 snapshot')
    p_csv.add_argument('--snapshot', type=Path, required=True, help='S7 *_snapshot.json from extract_s7_bag_to_csv.py')
    p_csv.add_argument('--payload-csv', type=Path, required=True, help='Offline payload trajectory CSV')
    p_csv.add_argument('--mass-g', type=float, required=True, help='True payload mass (g)')
    p_csv.add_argument('--already-ned', action='store_true', help='Set if payload CSV is already in NED coordinates')
    p_csv.add_argument('--out-csv', type=Path, default=None, help='Append row to aero_drop_samples.csv')

    p_xyz = sub.add_parser('from-coords', help='Compute from single touchdown coordinate + S7 snapshot')
    p_xyz.add_argument('--snapshot', type=Path, required=True, help='S7 *_snapshot.json from extract_s7_bag_to_csv.py')
    p_xyz.add_argument('--land-xyz', type=float, nargs=3, required=True, metavar=('X', 'Y', 'Z'),
                       help='Payload touchdown coordinate (mocap world by default, or NED with --already-ned)')
    p_xyz.add_argument('--mass-g', type=float, required=True, help='True payload mass (g)')
    p_xyz.add_argument('--gripper-z-offset', type=float, default=0.12, help='Gripper offset below A origin (m)')
    p_xyz.add_argument('--already-ned', action='store_true', help='Set if --land-xyz is already in NED')
    p_xyz.add_argument('--out-csv', type=Path, default=None, help='Append row to aero_drop_samples.csv')

    args = parser.parse_args(argv)
    a_pos, a_vel = _load_snapshot(args.snapshot)

    if args.cmd == 'from-mocap-csv':
        traj = _read_payload_csv(args.payload_csv, already_ned=args.already_ned)
        td = detect_first_touchdown(traj)
        rec = compute_signed_aero_offset(
            a_pos_rel_ned=a_pos,
            a_vel_rel_ned=a_vel,
            land_pos_ned=(td['x_land_ned'], td['y_land_ned'], td['z_land_ned']),
            mass_g=args.mass_g,
            payload_z_rel_ned=td['z_rel_ned'],
        )
    else:
        land_ned = tuple(args.land_xyz) if args.already_ned else mocap_to_ned(args.land_xyz)
        rec = compute_signed_aero_offset(
            a_pos_rel_ned=a_pos,
            a_vel_rel_ned=a_vel,
            land_pos_ned=land_ned,
            mass_g=args.mass_g,
            gripper_z_offset_m=args.gripper_z_offset,
        )

    if args.out_csv is not None:
        append_aero_sample(args.out_csv, rec)

    print(json.dumps(rec, indent=2, ensure_ascii=False))
    return 0


if __name__ == '__main__':
    sys.exit(main())
