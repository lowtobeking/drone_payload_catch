#!/usr/bin/env python3
"""测试双向 44 B 数传协议、串口伪帧头滑窗与真机 paper_mode 双链路隔离启动。"""
from __future__ import annotations

import importlib.util
import json
import os
import sys
import tempfile
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from payload_catch import telemetry_codec as tc  # noqa: E402


def test_extract_frames_false_magic_and_partial() -> None:
    p1 = tc.TelemetryPacket(
        seq_id=11, msg_type=tc.MSG_STATE, phase_code=1, t_send=100.5,
        pos_ned=(1.0, -0.5, -3.2), vel_ned=(0.8, 0.0, 0.0), m_hat_kg=0.2,
    )
    p2 = tc.pack_b_status(
        seq_id=12, t_send=100.6, ready=True, feasible=True,
        rel_xy=0.05, spd_xy=0.10, sigma_abs=0.06, sigma_rel=0.03,
        formation_start=True, formation_abort=False, caught=True,
        msg_type=tc.MSG_B_EVENT,
    )
    f1 = tc.encode_packet(p1)
    f2 = tc.encode_packet(p2)

    # 在真实帧前嵌入伪帧头 0xAA 0x55 与随机干扰，且尾部带半帧头 0xAA
    buf = bytearray(b'\xAA\x55\x11\x22\x33' + f1 + b'\x99\xAA\x55\x00' + f2 + b'\xAA')
    frames = tc.extract_frames(buf)
    assert len(frames) == 2, f'expected 2 frames, got {len(frames)}'
    assert frames[0] == f1 and frames[1] == f2
    assert bytes(buf) == b'\xAA'

    # 校验 B→A 事件帧 K=5 突发冗余与幂等去重
    tx = tc.BurstRedundancySender(k_burst=5, burst_dt_s=0.03)
    rx = tc.IdempotentReceiver(max_age_s=1.0)
    raw0 = tx.trigger_event(50.0, tc.MSG_B_EVENT, p2.phase_code, p2.pos_ned, p2.vel_ned, 0.0, 0.0)
    dec0, _, is_new0 = rx.receive(raw0, 50.05)
    assert dec0 is not None and is_new0 is True
    info = tc.unpack_b_status(dec0)
    assert info['ready'] is True and info['feasible'] is True
    assert info['formation_start'] is True and info['caught'] is True
    assert info['formation_abort'] is False
    raw1 = tx.poll_burst(50.035)
    assert raw1 is not None
    _, _, is_new1 = rx.receive(raw1, 50.09)
    assert is_new1 is False and rx.dup_event_count == 1
    print('  ✅ 伪帧头滑动寻帧 + B→A 双向状态/事件幂等去重 PASS')


def test_real_launch_paper_mode_isolation() -> None:
    try:
        from launch import LaunchContext
        from launch.actions import DeclareLaunchArgument, OpaqueFunction
        from launch.utilities import perform_substitutions
        from launch_ros.utilities import evaluate_parameters
    except ImportError:
        print('  ⚠️ 跳过 ROS launch 评估（无 launch_ros 环境）')
        return

    from tools.test_fleet import valid_config
    from payload_catch.fleet_runtime import load_fleet

    def _load(name: str):
        spec = importlib.util.spec_from_file_location(name, ROOT / 'launch' / name)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        return mod

    with tempfile.TemporaryDirectory() as directory:
        fleet, path = valid_config(Path(directory))
        digest = load_fleet(path)[2]
        for role in ('a', 'b'):
            ctx = LaunchContext()
            mod = _load('catch_real_launch.py')
            desc = _load(f'catch_real_{role}_launch.py').generate_launch_description()
            ctx.launch_configurations['deployment_role'] = 'both'
            for act in desc.entities:
                if isinstance(act, DeclareLaunchArgument):
                    act.execute(ctx)
                elif isinstance(act, OpaqueFunction) and len(ctx.launch_configurations) == 1:
                    act.execute(ctx)
            ctx.launch_configurations.update(
                fleet_config=str(path),
                release_id='b' * 64,
                paper_mode='true',
                aero_calib_file='/tmp/calib_aero.json',
                telemetry_serial_port='/dev/ttyUSB0',
            )
            host = fleet['hosts'][role]
            with patch.dict(
                os.environ,
                ROS_DOMAIN_ID='42',
                ROS_LOCALHOST_ONLY='0',
                RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
                FLEET_CONFIG_DIGEST=digest,
                FLEET_ROLE=role,
            ), patch.object(mod.socket, 'gethostname', return_value=host['hostname']), patch.object(
                mod.subprocess,
                'check_output',
                return_value=json.dumps([{'addr_info': [{'local': host['ip']}]}]),
            ):
                nodes = mod._nodes(ctx)

            def _exe(node):
                v = node.node_executable
                return v if isinstance(v, str) else perform_substitutions(ctx, v)

            exes = {_exe(n) for n in nodes}
            if role == 'a':
                assert exes == {
                    'safety_supervisor', 'release_guard',
                    'a_node', 'payload_servo', 'telemetry_bridge',
                }, exes
                a_node = next(n for n in nodes if _exe(n) == 'a_node')
                ap = evaluate_parameters(ctx, a_node._Node__parameters)[0]
                assert ap['publish_state'] is True
                assert ap['release_gate_mode'] == 'certificate'
                assert ap['adaptive_gap_enable'] is True
                assert ap['aero_calib_file'] == '/tmp/calib_aero.json'
                assert abs(ap['sigma_tau_servo'] - 0.0504) < 1e-9
                assert abs(ap['servo_delay_mean_s'] - 0.8106) < 1e-9
                assert ap['release_lead'] >= 1.25, ap['release_lead']
                assert ap['preflight_local_only'] is True
                assert ap['preflight_require_battery'] is True
                assert ap['require_fleet_link'] is False
                sup_a = next(n for n in nodes if _exe(n) == 'safety_supervisor')
                sp_a = evaluate_parameters(ctx, sup_a._Node__parameters)[0]
                assert list(sp_a['monitored_drones']) == [0]
                assert sp_a['require_battery'] is True
            else:
                # 双链路物理隔离：B 机本机独立监督 d1（免电池），严禁拉起跨机 relnav_node
                assert 'relnav_node' not in exes
                assert exes == {'safety_supervisor', 'telemetry_bridge', 'b_node'}, exes
                b_node = next(n for n in nodes if _exe(n) == 'b_node')
                bp = evaluate_parameters(ctx, b_node._Node__parameters)[0]
                assert bp['keepout_mode'] == 'ellipsoid_cbf'
                assert bp['blind_ballistic_intercept'] is True
                assert bp['room_fence_cbf'] is True
                assert abs(bp['a_dive'] - 1.6) < 1e-9
                assert bp['aero_calib_file'] == '/tmp/calib_aero.json'
                assert bp['release_lead'] >= 1.25, bp['release_lead']
                assert bp['preflight_local_only'] is True
                assert bp['preflight_require_battery'] is False
                assert bp['require_fleet_link'] is False
                sup_b = next(n for n in nodes if _exe(n) == 'safety_supervisor')
                sp_b = evaluate_parameters(ctx, sup_b._Node__parameters)[0]
                assert list(sp_b['monitored_drones']) == [1]
                assert sp_b['require_battery'] is False

            bridge = next(n for n in nodes if _exe(n) == 'telemetry_bridge')
            brp = evaluate_parameters(ctx, bridge._Node__parameters)[0]
            assert brp['role'] == role and brp['transport'] == 'serial'
            assert brp['serial_port'] == '/dev/ttyUSB0'
    print('  ✅ 真机 paper_mode 双链路隔离启动与参数透传 PASS')


def main() -> int:
    test_extract_frames_false_magic_and_partial()
    test_real_launch_paper_mode_isolation()
    print('✅ test_telemetry_bridge_and_launch 全部通过')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
