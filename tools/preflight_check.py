#!/usr/bin/env python3
"""起飞前自检（preflight）——在跑 SITL / 真机之前，先确认"能不能飞"。

    python3 tools/preflight_check.py                 # 离线静态检查（构建/依赖/配置）
    python3 tools/preflight_check.py --sitl          # SITL 严格：PX4/world/gz/agent/ROS 缺失即失败
    python3 tools/preflight_check.py --live          # 额外探测正在运行的 PX4 话题（ros2 CLI，只读）

约定：世界系 NED；本文件**不 import rclpy**（用 `ros2` CLI 子进程探测），
所以离线/无 ROS 机器也能跑。退出码：0=全通过（可含 warn），1=有 fail。

设计成"可单测"：静态检查逻辑是纯函数 `check_environment(env, root, ...)`，
`tools/test_preflight.py` 用假 env/假文件系统覆盖各种缺项组合。
"""
from __future__ import annotations

import argparse
import importlib.util
import json
import os
import re
import shutil
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from payload_catch.preflight_health import BATTERY_MIN

# 运行时（live）探测需要的 PX4 话题（1.16 命名）
LIVE_TOPICS = [
    '/fmu/out/vehicle_status_v1',
    '/fmu/out/vehicle_local_position',
    '/fmu/out/vehicle_attitude',
    '/fmu/out/failsafe_flags',
    '/fmu/out/estimator_status_flags',
    '/px4_1/fmu/out/vehicle_local_position',
]


@dataclass
class Res:
    name: str
    status: str          # ok | warn | fail
    detail: str = ''


def _has_dep(mod: str) -> bool:
    return importlib.util.find_spec(mod) is not None


def check_environment(env, root, *, strict_sitl: bool = False,
                      which=shutil.which, isfile=os.path.isfile,
                      isdir=os.path.isdir, has_dep=_has_dep) -> list:
    """纯函数：给定 env/文件系统探测函数，返回检查结果列表。

    strict_sitl=True 时，PX4/world/gz/agent/ROS 缺失算 fail（跑 SITL 必须全绿）；
    否则只算 warn（纯离线算法层不依赖它们）。
    """
    root = Path(root)
    R: list = []

    def add(name, cond, detail='', level='fail'):
        R.append(Res(name, 'ok' if cond else level, '' if cond else detail))

    offline_level = 'fail' if strict_sitl else 'warn'

    # ── 仓库文件 ──
    add('config/catch_scenarios.yaml', isfile(str(root / 'config' / 'catch_scenarios.yaml')),
        '单一真值源缺失')
    add('models/ 目录', isdir(str(root / 'models')), 'Gazebo 模型缺失', offline_level)
    add('launch/ 目录', isdir(str(root / 'launch')), 'launch 缺失')

    # ── Python 依赖 ──
    for m in ('numpy', 'scipy', 'yaml'):
        add(f'python:{m}', has_dep(m), '未安装（离线算法层需要）')
    add('python:acados_template', has_dep('acados_template'),
        'MPC 工况不可用', 'warn')
    add('python:rclpy', has_dep('rclpy'), 'SITL/真机不可用', offline_level)
    add('python:px4_msgs', has_dep('px4_msgs'), 'SITL 不可用', offline_level)

    # ── 环境变量 ──
    px4 = str(env.get('PX4_DIR', '') or '')
    add('PX4_DIR 已设置', bool(px4), '未 source env.sh', offline_level)
    if px4:
        add('PX4 SITL 可执行',
            isfile(str(Path(px4) / 'build' / 'px4_sitl_default' / 'bin' / 'px4')),
            f'{px4}/build/.../bin/px4 缺失（未 build）', offline_level)
    world = str(env.get('SITL_WORLD', '') or '')
    add('SITL_WORLD 存在', bool(world) and isfile(world), world or '未设置', offline_level)
    add('RMW_IMPLEMENTATION=rmw_fastrtps_cpp',
        env.get('RMW_IMPLEMENTATION') == 'rmw_fastrtps_cpp',
        str(env.get('RMW_IMPLEMENTATION', '(空)')) + '（PX4 话题可能静默不可见）',
        offline_level)
    add('GZ_SIM_RESOURCE_PATH 非空', bool(env.get('GZ_SIM_RESOURCE_PATH')),
        'Gazebo 找不到 PX4 模型', 'warn')
    acados = str(env.get('ACADOS_SOURCE_DIR', '') or '')
    add('ACADOS_SOURCE_DIR 存在', bool(acados) and isdir(acados),
        (acados or '未设置') + '（MPC 不可用 / libqpOASES 可能缺失）', 'warn')

    # ── 可执行 ──
    for b in ('gz', 'ros2', 'MicroXRCEAgent'):
        add(f'binary:{b}', which(b) is not None, '未在 PATH', offline_level)
    return R


def _run(cmd, timeout=8):
    try:
        p = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
        return p.returncode, p.stdout
    except (OSError, subprocess.SubprocessError):
        return 1, ''


def live_checks(runner=_run) -> list:
    """回退用：ros2 CLI 快照探测（无 rclpy 时）。"""
    R: list = []
    rc, out = runner(['ros2', 'topic', 'list'], timeout=15)
    topics = set(out.split())
    for t in LIVE_TOPICS:
        R.append(Res(f'话题 {t}', 'ok' if t in topics else 'fail',
                     '' if t in topics else '未发布（PX4/agent 未就绪？）'))
    # 位置有效性
    rc, out = runner(['ros2', 'topic', 'echo', '/fmu/out/vehicle_local_position',
                      '--qos-reliability', 'best_effort', '--once'], timeout=10)
    xy = 'xy_valid: true' in out
    z = 'z_valid: true' in out
    dr = 'dead_reckoning: true' in out
    R.append(Res('EKF xy_valid', 'ok' if xy else 'fail', '' if xy else '水平位置无效'))
    R.append(Res('EKF z_valid', 'ok' if z else 'fail', '' if z else '垂直位置无效'))
    R.append(Res('非 dead_reckoning', 'ok' if (out and not dr) else 'fail',
                 '' if (out and not dr) else 'EKF 在死推算/无输出'))
    # 预检故障标志（failsafe_flags.local_position_invalid 应为 false）
    if '/fmu/out/failsafe_flags' in topics:
        _, ff = runner(['ros2', 'topic', 'echo', '/fmu/out/failsafe_flags',
                        '--qos-reliability', 'best_effort', '--once'], timeout=10)
        bad = 'local_position_invalid: true' in ff
        R.append(Res('failsafe_flags 无 local_position_invalid',
                     'fail' if bad else 'ok',
                     'local_position_invalid=true' if bad else ''))
    return R


def probe_live(runner=_run, gps=False, rc=False, sitl_ground_mag=False,
               drone='both', require_battery=True) -> list:
    """优先用 `tools/live_probe.py`（持续订阅，覆盖 EKF/failsafe/磁/IMU/GPS）；
    不可用或结果不完整时明确失败，禁止回退快照放行。"""
    script = Path(__file__).resolve().parent / 'live_probe.py'
    cmd = [sys.executable, str(script), '--json', '--seconds', '5',
           '--drone', str(drone)]
    if gps:
        cmd.append('--gps')
    if rc:cmd.append('--rc')
    if not require_battery:
        cmd.append('--no-battery')
    if sitl_ground_mag:
        cmd.append('--sitl-ground-mag')
    rc, out = runner(cmd, timeout=25)
    expected_keys = {'0', '1'} if str(drone) == 'both' else {str(drone)}
    try:
        raw = json.loads(out)
    except (ValueError, TypeError):
        return [Res('持续健康探测', 'fail', '探测失败；禁止回退快照放行')]
    if not isinstance(raw, dict) or set(raw) != expected_keys:
        return [Res('持续健康探测', 'fail', f'缺少预期机群结果 {sorted(expected_keys)}')]
    R = []
    for drone_k, items in raw.items():
        if not isinstance(items, list) or not items or any(
                not isinstance(it, dict) or it.get('status') not in ('ok', 'warn', 'fail')
                or not isinstance(it.get('name'), str) for it in items):
            return [Res('持续健康探测', 'fail', '健康结果格式无效')]
        for it in items:
            R.append(Res(f'd{drone_k}: {it["name"]}', it["status"], it.get('detail', '')))
    if rc != 0 and not any(r.status == 'fail' for r in R):
        R.append(Res('持续健康探测', 'fail', '探测进程异常退出'))
    return R


def probe_params(runner=_run, param_file=None, mavlink=None, profile='sitl',
                 system_id=None, require_battery=True):
    """调 tools/preflight_params.py 合并飞控参数检查结果；无来源时返回 None。"""
    if not param_file and not mavlink:
        return None
    script = Path(__file__).resolve().parent / 'preflight_params.py'
    cmd = [sys.executable, str(script), '--json', '--profile', profile]
    if param_file:
        cmd += ['--file', param_file]
    if mavlink:
        cmd += ['--mavlink', mavlink]
    if system_id is not None:
        cmd += ['--system-id', str(system_id)]
    if not require_battery:
        cmd.append('--no-battery')
    rc, out = runner(cmd, timeout=90)
    try:
        raw = json.loads(out)
    except (ValueError, TypeError):
        return None
    if (not isinstance(raw, dict) or not isinstance(raw.get('issues'), list)
            or not raw['issues'] or (system_id is not None and raw.get('system_id') != system_id)):
        return None
    try:
        results = [Res(f'fcu: {it["name"]}', it.get('status') or it['level'], it.get('detail', ''))
                   for it in raw['issues']]
    except (KeyError, TypeError):
        return None
    if any(r.status not in ('ok', 'warn', 'fail') for r in results):
        return None
    if rc != 0 and not any(r.status == 'fail' for r in results):
        results.append(Res('fcu 参数读取', 'fail', '检查进程异常退出'))
    return results


def check_px4_logs(log_dir, drone_ids=(0, 1), isfile=os.path.isfile,
                   read_text=None) -> list:
    """起飞前扫 PX4 日志（grep -a 风格）。

    - `Ready for takeoff` 必须在（否则 fail）；
    - **致命**故障（`Gyro #0 fail: STALE` / `Arming denied`）→ fail；
    - 其余 `Preflight Fail` → **warn**（本项目 B 有固有健康告警，
      且 `Preflight Fail: ekf2 missing data` 是启动瞬态，不能当硬失败）。
    """
    log_dir = Path(log_dir)
    if read_text is None:
        def read_text(p):
            return Path(p).read_text(encoding='utf-8', errors='ignore')
    FATAL = ('Gyro #0 fail: STALE', 'Arming denied')
    R: list = []
    for i in drone_ids:
        p = log_dir / f'px4_{i}.log'
        if not isfile(str(p)):
            R.append(Res(f'px4_{i}.log 存在', 'warn', f'{p} 缺失（SITL 未起？）'))
            continue
        txt = read_text(str(p))
        rdy = 'Ready for takeoff' in txt
        R.append(Res(f'd{i} Ready for takeoff', 'ok' if rdy else 'fail',
                     '' if rdy else '未就绪'))
        fatal = [k for k in FATAL if k in txt]
        R.append(Res(f'd{i} 无致命故障', 'fail' if fatal else 'ok', '；'.join(fatal)))
        warns = sorted(set(re.findall(r'Preflight Fail[^\n]*', txt)))
        R.append(Res(f'd{i} Preflight 告警', 'warn' if warns else 'ok',
                     '；'.join(warns[:3])))
    return R


def _print(results: list) -> tuple:
    icon = {'ok': '✅', 'warn': '⚠️ ', 'fail': '❌'}
    for r in results:
        line = f'  {icon.get(r.status, "?")} {r.name}'
        if r.detail:
            line += f'   — {r.detail}'
        print(line)
    n_fail = sum(r.status == 'fail' for r in results)
    n_warn = sum(r.status == 'warn' for r in results)
    return n_fail, n_warn


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description='起飞前自检（preflight）')
    ap.add_argument('--sitl', action='store_true', help='SITL 严格模式（PX4/ROS 缺失即 fail）')
    ap.add_argument('--live', action='store_true', help='额外探测运行中的 PX4 话题')
    ap.add_argument('--gps', action='store_true', help='--live 时加 GPS 严格门（室外）')
    ap.add_argument('--rc',action='store_true',help='require independent RC input before takeoff')
    ap.add_argument('--role', choices=['both', 'a', 'b'], default='both',
                    help='物理 DDS 隔离单机自检角色（默认 both；a=仅查 d0，b=仅查 d1）')
    ap.add_argument('--no-battery', action='store_true',
                    help='跳过电池健康/参数检查（仅允许 --role b）')
    ap.add_argument('--logs', nargs='?', const=os.path.expanduser('~/px4_logs'), default=None,
                    help='扫 PX4 日志门（默认 ~/px4_logs）：Ready 必须有、预检故障必须无')
    ap.add_argument('--params', action='store_true',
                    help='飞控参数检查（需 --param-file 或 --param-mavlink）')
    ap.add_argument('--param-file', help='参数 dump 文件')
    ap.add_argument('--param-mavlink', help='MAVLink 连接串，如 udpout:127.0.0.1:18570')
    ap.add_argument('--param-mavlink-a', help='A 飞控连接（system ID 1）')
    ap.add_argument('--param-mavlink-b', help='B 飞控连接（system ID 2）')
    ap.add_argument('--write-approval', help='仅完整 live + 双机参数通过后写起飞授权记录')
    ap.add_argument('--param-profile', choices=['sitl', 'indoor', 'outdoor'], default=None)
    ap.add_argument('--json', action='store_true', help='输出 JSON')
    args = ap.parse_args(argv)
    if args.no_battery and args.role != 'b':
        ap.error('--no-battery 仅允许用于 --role b（A 机必须保留 40% 电池检查）')
    expected_ids = [0, 1] if args.role == 'both' else ([0] if args.role == 'a' else [1])
    req_batt = not args.no_battery
    if args.write_approval:
        need_a = 0 in expected_ids and not args.param_mavlink_a
        need_b = 1 in expected_ids and not args.param_mavlink_b
        if not args.live or need_a or need_b:
            ap.error('起飞授权必须包含 --live 和对应机型的 --param-mavlink-a/--param-mavlink-b')
    if args.write_approval:
        Path(args.write_approval).unlink(missing_ok=True)

    mode = 'SITL' if args.sitl else '离线'
    extra = '+live' if args.live else ''
    extra += '+logs' if args.logs is not None else ''
    extra += '+params' if args.params else ''
    if not args.json:
        print(f'=== 起飞前自检（{mode}{extra}）===')
    results = check_environment(dict(os.environ), ROOT, strict_sitl=args.sitl)
    if args.live:
        drone_arg = 'both' if args.role == 'both' else ('0' if args.role == 'a' else '1')
        live = probe_live(gps=args.gps, rc=args.rc,
                          sitl_ground_mag=(args.param_profile == 'sitl'),
                          drone=drone_arg, require_battery=req_batt)
        results += live
    if args.logs is not None:
        results += check_px4_logs(args.logs, drone_ids=tuple(expected_ids))
    if args.params:
        prof = args.param_profile or ('sitl' if args.sitl else 'indoor')
        pr = probe_params(param_file=args.param_file, mavlink=args.param_mavlink,
                          profile=prof, require_battery=req_batt)
        if pr is None:
            results.append(Res('fcu 参数检查', 'fail',
                               '缺少参数来源或读取失败；禁止跳过'))
        else:
            results += pr

    checked = []
    for i, conn in enumerate((args.param_mavlink_a, args.param_mavlink_b)):
        if conn:
            pr = probe_params(mavlink=conn, profile=args.param_profile or 'outdoor',
                              system_id=i + 1, require_battery=(req_batt if i == 1 else True))
            if pr is None:
                results.append(Res(f'd{i} 飞控参数', 'fail', '参数读取失败／飞控身份错误'))
            else:
                results += [Res(f'd{i}: {r.name}', r.status, r.detail) for r in pr]
                if not any(r.status == 'fail' for r in pr):
                    checked.append(i)
    if args.write_approval and not any(r.status == 'fail' for r in results):
        report = dict(schema=1, passed=True, checked_at=time.time(), drone_ids=expected_ids,
                      battery_min=(BATTERY_MIN if req_batt else 0.0),
                      gps=args.gps, rc=args.rc, params_checked=checked,
                      profile=args.param_profile or 'outdoor')
        target = Path(args.write_approval)
        tmp = target.with_suffix(target.suffix + '.tmp')
        tmp.write_text(json.dumps(report), encoding='utf-8')
        tmp.replace(target)

    if args.json:
        print(json.dumps([r.__dict__ for r in results], ensure_ascii=False, indent=2))
        return 1 if any(r.status == 'fail' for r in results) else 0

    n_fail, n_warn = _print(results)
    print(f'--- 汇总：fail={n_fail} warn={n_warn} ---')
    if n_fail:
        print('❌ 起飞前自检未通过（修掉 fail 再起飞）')
        return 1
    print('✅ 起飞前自检通过' + ('（有 warn，注意）' if n_warn else ''))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
