#!/usr/bin/env python3
"""Unit tests for Stage 5 S6 solo Drone B hover/catch node, launch, bag extractor, and serial MAVLink parser."""
from __future__ import annotations

import ast
import math
import sys
import types
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / 'tools'))

import analyze_solo_flight as asf
import calibrate_b_hover_thrust as cbht
import extract_s6_bag_to_csv as ext
import preflight_params as pp


def test_quat_and_impact_slicing():
    # Identity quaternion -> 0 roll, 0 pitch
    r, p = ext.quat_to_roll_pitch_deg([1.0, 0.0, 0.0, 0.0])
    assert abs(r) < 1e-6 and abs(p) < 1e-6

    # Synthetic 20 Hz flight at z_alt=1.20m with 1 ground bump (ignored) and 2 hover catches
    samples = []
    for k in range(320):  # 16.0 s
        t = k * 0.05
        if t < 2.0:
            # Ground phase (alt=0.2m) with false IMU spike -> must be ignored
            z_ned = -0.20
            vz_ned = 0.0
            imu_dev = 8.0 if abs(t - 1.0) < 0.03 else 0.1
            roll = pitch = 0.0
        else:
            z_ned = -1.20
            vz_ned = 0.0
            imu_dev = 0.2
            roll = pitch = 0.5
            # Catch 1 at t=5.0s (97g, drops 0.12m -> z_min=1.08m)
            if 5.0 <= t <= 6.2:
                dt = t - 5.0
                drop = 0.12 * math.sin(min(math.pi, dt * math.pi / 0.8))
                z_ned = -(1.20 - drop)
                vz_ned = 0.35 if dt < 0.2 else -0.15
                imu_dev = 5.5 if dt < 0.08 else 0.4
                roll = 4.5 * math.exp(-dt * 4.0)
            # Catch 2 at t=11.0s (282g, drops 0.28m -> z_min=0.92m)
            if 11.0 <= t <= 12.5:
                dt = t - 11.0
                drop = 0.28 * math.sin(min(math.pi, dt * math.pi / 0.9))
                z_ned = -(1.20 - drop)
                vz_ned = 0.55 if dt < 0.2 else -0.20
                imu_dev = 9.0 if dt < 0.08 else 0.5
                pitch = 6.0 * math.exp(-dt * 3.5)
        samples.append({
            't': t,
            'z_ned': z_ned,
            'vz_ned': vz_ned,
            'roll_deg': roll,
            'pitch_deg': pitch,
            'imu_az_dev': imu_dev,
            'contact_flag': False,
        })

    impacts = ext.detect_impact_times(samples, imu_dev_thresh=3.5, vz_thresh=0.25, min_alt_m=0.65, min_gap_s=4.0)
    assert len(impacts) == 2, f'expected 2 impacts, got {impacts}'
    assert abs(impacts[0] - 5.0) <= 0.1 and abs(impacts[1] - 11.0) <= 0.1

    rows = ext.slice_catch_events(samples, impacts, masses_g=[97.0, 282.0], ff_enabled=True)
    str_rows = [{k: str(v) for k, v in row.items()} for row in rows]
    res = asf.analyze_b_catch_rows(str_rows, min_clearance_dod_m=0.80)
    assert res['n_trials'] == 2
    assert res['dod_pass'] is True
    drops = {tr['mass_g']: tr for tr in res['trials']}
    assert 0.08 <= drops[97.0]['drop_m'] <= 0.16
    assert 0.22 <= drops[282.0]['drop_m'] <= 0.34
    assert drops[282.0]['z_b_min_m'] >= 0.85


def test_serial_mavlink_open_parser():
    import struct
    # Verify PX4 bytewise INT32 union decoding (e.g. -1 -> NaN float bits, 4 -> 5.6e-45)
    raw_neg1 = struct.unpack('<f', struct.pack('<i', -1))[0]
    raw_4 = struct.unpack('<f', struct.pack('<i', 4))[0]
    assert pp.decode_param_value(raw_neg1, 6, bytewise=True) == -1.0
    assert pp.decode_param_value(raw_4, 6, bytewise=True) == 4.0
    assert pp.decode_param_value(0.5, 9, bytewise=True) == 0.5

    captured = {}
    fake_mavutil = types.SimpleNamespace(
        mavlink_connection=lambda conn, **kw: captured.update({'conn': conn, 'kw': kw}) or 'MOCK_CONN'
    )
    fake_pkg = types.ModuleType('pymavlink')
    fake_pkg.mavutil = fake_mavutil
    old_pkg = sys.modules.get('pymavlink')
    old_sub = sys.modules.get('pymavlink.mavutil')
    try:
        sys.modules['pymavlink'] = fake_pkg
        sys.modules['pymavlink.mavutil'] = fake_mavutil
        conn, is_ser = pp._open_mavlink('serial:/dev/ttyUSB0:57600')
        assert conn == 'MOCK_CONN' and is_ser is True
        assert captured['conn'] == '/dev/ttyUSB0' and captured['kw'].get('baud') == 57600

        captured.clear()
        conn2, is_ser2 = pp._open_mavlink('udpout:127.0.0.1:18571')
        assert conn2 == 'MOCK_CONN' and is_ser2 is False
        assert captured['conn'] == 'udpout:127.0.0.1:18571' and captured['kw'] == {}
    finally:
        if old_pkg is None:
            sys.modules.pop('pymavlink', None)
        else:
            sys.modules['pymavlink'] = old_pkg
        if old_sub is None:
            sys.modules.pop('pymavlink.mavutil', None)
        else:
            sys.modules['pymavlink.mavutil'] = old_sub


def test_s6_node_launch_and_safety_gates():
    node_src = (ROOT / 'payload_catch' / 's6_solo_b_node.py').read_text(encoding='utf-8')
    launch_src = (ROOT / 'launch' / 's6_solo_b_launch.py').read_text(encoding='utf-8')
    setup_src = (ROOT / 'setup.py').read_text(encoding='utf-8')
    ast.parse(node_src)
    ast.parse(launch_src)
    assert 'class S6SoloBNode(Px4Drone):' in node_src
    assert 'compute_admittance_vz' in node_src
    assert "'target_alt_m', 0.40" in node_src
    assert "'land_on_gcs_loss', True" in node_src
    assert 'self.gcs_connection_lost' in node_src
    assert "'safety_supervisor'" in launch_src
    assert "'monitored_drones': [1]" in launch_src
    assert "'require_rc': True" in launch_src
    assert "'preflight_report': LaunchConfiguration('preflight_report')" in launch_src
    assert "'target_alt_m': '0.40'" in launch_src
    assert "'contact_imu_thresh': '8.0'" in launch_src
    assert "'contact_imu_thresh', 8.0" in node_src
    assert 's6_solo_b = payload_catch.s6_solo_b_node:main' in setup_src


def test_hover_thrust_calibrator():
    samples = [
        {'hover_thrust': 0.50, 'valid': 1.0, 'alt_m': 0.10, 'vz_ned': 0.0},  # ground ignored
        {'hover_thrust': 0.60, 'valid': 1.0, 'alt_m': 0.50, 'vz_ned': 0.40}, # fast vz ignored
        {'hover_thrust': 0.48, 'valid': 0.0, 'alt_m': 0.50, 'vz_ned': 0.0},  # invalid ignored
    ] + [
        {'hover_thrust': 0.462 + (i % 3) * 0.002, 'valid': 1.0, 'alt_m': 0.45, 'vz_ned': 0.02}
        for i in range(15)
    ]
    res = cbht.summarize_hover_thrust(samples, min_alt_m=0.25, max_abs_vz=0.15, min_valid_samples=10)
    assert res['ok'] is True and res['count'] == 15
    assert abs(float(res['recommended_mpc_thr_hover']) - 0.464) <= 0.002

    ok, _ = cbht.validate_hover_thrust_write(0.464, mpc_thr_min=0.12)
    assert ok is True
    bad1, _ = cbht.validate_hover_thrust_write(0.15, mpc_thr_min=0.12)
    assert bad1 is False
    bad2, _ = cbht.validate_hover_thrust_write(0.85, mpc_thr_min=0.12)
    assert bad2 is False


if __name__ == '__main__':
    test_quat_and_impact_slicing()
    test_serial_mavlink_open_parser()
    test_s6_node_launch_and_safety_gates()
    test_hover_thrust_calibrator()
    print('test_s6_solo_b PASS')
