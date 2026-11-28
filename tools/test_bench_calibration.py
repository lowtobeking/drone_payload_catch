#!/usr/bin/env python3
"""test_bench_calibration.py —— S2 地面台架标定三件套与 AeroCalibrationTable 持久化单测（零 ROS 依赖）。

覆盖：
1. `coord_cert.AeroCalibrationTable` 的 JSON / YAML 往返序列化；
2. `tools/bench_servo_latency.py` 统计逻辑、安全门禁拦截（禁止未授权硬件监听）与 `--mock` 端到端验证；
3. `tools/bench_telemetry_radio.py` 44 B 串口帧流同步切分器（含噪声/伪帧头/粘包）、K=1/3/5 冗余统计与 `--mock` 端到端验证；
4. `tools/fit_aero_table.py` 联合最小二乘正交分解精度、双 CSV 格式解析与 `--mock` 端到端导出并回读验证。
"""
from __future__ import annotations

import csv
import json
import os
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from payload_catch import coord_cert as cc              # noqa: E402
from payload_catch import telemetry_codec as tc         # noqa: E402
from tools import bench_servo_latency as bsl            # noqa: E402
from tools import bench_telemetry_radio as btr          # noqa: E402
from tools import fit_aero_table as fat                 # noqa: E402

FAIL = []


def check(name: str, cond: bool, detail: str = '') -> None:
    print(f'  {"✅" if cond else "❌"} {name}' + (f'  {detail}' if detail else ''))
    if not cond:
        FAIL.append(name)


with tempfile.TemporaryDirectory(prefix='bench_calib_test_') as tmp_dir:
    tmp = Path(tmp_dir)

    print('=== 1. AeroCalibrationTable JSON / YAML 序列化与回读 ===')
    tbl_orig = cc.AeroCalibrationTable(
        mean_coeff_by_mass={0.10: 0.048, 0.20: 0.029, 0.30: 0.019},
        sigma_by_mass={0.10: 0.031, 0.20: 0.021, 0.30: 0.015},
        track_by_mass={0.10: 0.036, 0.20: 0.039, 0.30: 0.042},
        static_bias_xy=(0.008, -0.005),
    )
    j_path = tmp / 'aero.json'
    y_path = tmp / 'aero.yaml'
    tbl_orig.save(j_path)
    tbl_orig.save(y_path)
    tbl_j = cc.AeroCalibrationTable.from_file(j_path)
    tbl_y = cc.AeroCalibrationTable.from_file(y_path)
    check('AeroCalibrationTable JSON 往返完全一致', tbl_j.to_dict() == tbl_orig.to_dict())
    check('AeroCalibrationTable YAML 往返完全一致', tbl_y.to_dict() == tbl_orig.to_dict())

    print('\n=== 2. bench_servo_latency.py 统计、门禁与 --mock 端到端 ===')
    # 未传 --allow-hardware 必须被安全门禁拦截（返回码 2）
    rc_blocked = bsl.main(['--live-listen', '--trials', '5'])
    check('--live-listen 缺少 --allow-hardware 被安全门禁拦截', rc_blocked == 2, f'rc={rc_blocked}')

    # 无效样本与超时样本过滤
    mixed = [
        bsl.ServoSample(1, 10.0, 10.055, mass_g=100.0, valid=True),
        bsl.ServoSample(2, 11.0, 11.062, mass_g=200.0, valid=True),
        bsl.ServoSample(3, 12.0, 12.058, mass_g=300.0, valid=True),
        bsl.ServoSample(4, 13.0, 12.990, mass_g=200.0, valid=True),   # 负延迟异常
        bsl.ServoSample(5, 14.0, 16.500, mass_g=200.0, valid=True),   # 卡钩超时异常
        bsl.ServoSample(6, 15.0, 15.060, mass_g=200.0, valid=False),  # 手工标无效
    ]
    st_mix = bsl.compute_servo_stats(mixed, min_trials=3)
    check('无效/负延迟/卡钩样本被正确剔除', st_mix['n_valid'] == 3 and st_mix['n_invalid'] == 3,
          f'valid={st_mix["n_valid"]}, invalid={st_mix["n_invalid"]}')
    check('满足均值目标与样本数门限', st_mix['meets_paper_target'] is True and st_mix['mean_s'] < 0.10)

    # --mock 端到端产出 JSON + CSV + PNG + PDF
    servo_json = tmp / 'servo.json'
    servo_csv = tmp / 'servo.csv'
    servo_fig = tmp / 'fig_servo'
    rc_servo = bsl.main([
        '--mock', '--trials', '36', '--seed', '7',
        '--out-json', str(servo_json), '--out-csv', str(servo_csv), '--out-fig', str(servo_fig),
    ])
    servo_data = json.loads(servo_json.read_text(encoding='utf-8'))
    check('bench_servo_latency --mock 退出码 0 且有效样本 ≥ 30',
          rc_servo == 0 and servo_data['n_valid'] == 36 and servo_data['meets_paper_target'])
    check('bench_servo_latency 生成 PNG 与 PDF 预览图',
          servo_fig.with_suffix('.png').stat().st_size > 5000
          and servo_fig.with_suffix('.pdf').stat().st_size > 5000)

    # 验证 CSV 回读解析模式
    servo_json2 = tmp / 'servo_from_csv.json'
    rc_servo_csv = bsl.main(['--input-csv', str(servo_csv), '--out-json', str(servo_json2), '--no-plot'])
    servo_data2 = json.loads(servo_json2.read_text(encoding='utf-8'))
    check('bench_servo_latency --input-csv 离线重算与原始均值一致',
          rc_servo_csv == 0 and abs(servo_data2['mean_s'] - servo_data['mean_s']) < 1e-6)

    print('\n=== 3. bench_telemetry_radio.py 串口帧同步、K=1/3/5 冗余与 --mock ===')
    pkt1 = tc.TelemetryPacket(11, tc.MSG_STATE, 1, 100.1, (1.0, 2.0, -3.2), (0.8, 0.0, 0.0), 0.25, 0.0)
    pkt2 = tc.TelemetryPacket(12, tc.MSG_COMMIT, 3, 100.2, (1.1, 2.0, -3.2), (0.8, 0.0, 0.0), 0.25, 0.40)
    raw1 = tc.encode_packet(pkt1)
    raw2 = tc.encode_packet(pkt2)
    # 构造含垃圾字节 + 伪帧头 0xAA 0x55 + 完整帧1 + 粘包完整帧2 + 半包尾部的复杂字节流
    stream = bytearray(b'\x00\xff\xaa\x55junk_bad_crc' + raw1 + raw2 + raw1[:15])
    extracted = btr.extract_frames_from_buffer(stream)
    check('串口帧同步提取器精准切出 2 帧并保留 15 B 半包',
          len(extracted) == 2 and extracted[0] == raw1 and extracted[1] == raw2 and len(stream) == 15,
          f'extracted={len(extracted)}, rem={len(stream)}')

    radio_json = tmp / 'radio.json'
    radio_csv = tmp / 'radio.csv'
    radio_fig = tmp / 'fig_radio'
    rc_radio = btr.main([
        '--mock', '--duration-s', '20', '--rate-hz', '20', '--seed', '11',
        '--out-json', str(radio_json), '--out-csv', str(radio_csv), '--out-fig', str(radio_fig),
    ])
    radio_data = json.loads(radio_json.read_text(encoding='utf-8'))
    k5_20 = [r for r in radio_data['burst_k_evaluation']['by_k']['5'] if abs(r['loss_rate'] - 0.20) < 1e-6][0]
    k1_20 = [r for r in radio_data['burst_k_evaluation']['by_k']['1'] if abs(r['loss_rate'] - 0.20) < 1e-6][0]
    check('bench_telemetry_radio --mock 退出码 0、帧长 44B 且丢包 < 2%',
          rc_radio == 0 and radio_data['frame_size_bytes'] == 44 and radio_data['meets_loss_target'],
          f'loss={radio_data["loss_rate_pct"]:.2f}%, d_max={radio_data["d_max_s"]*1000:.1f}ms')
    check('20% 丢包下 K=5 事件到达率 ≥ 99% 显著优于 K=1',
          k5_20['empirical_delivery_rate'] >= 0.99 and k5_20['empirical_delivery_rate'] > k1_20['empirical_delivery_rate'] + 0.12,
          f'K5={k5_20["empirical_delivery_rate"]*100:.1f}%, K1={k1_20["empirical_delivery_rate"]*100:.1f}%')
    check('bench_telemetry_radio 生成 PNG 与 PDF 预览图',
          radio_fig.with_suffix('.png').stat().st_size > 5000
          and radio_fig.with_suffix('.pdf').stat().st_size > 5000)

    print('\n=== 4. fit_aero_table.py 正交分解精度与 --mock 端到端 ===')
    # 无噪精确恢复真值验证
    true_tbl = cc.AeroCalibrationTable(
        mean_coeff_by_mass={0.10: 0.050, 0.20: 0.030, 0.30: 0.018},
        sigma_by_mass={0.10: 1e-6, 0.20: 1e-6, 0.30: 1e-6},
        static_bias_xy=(0.012, -0.007),
    )
    clean_samples = fat.generate_mock_drop_samples(
        masses_kg=(0.10, 0.20, 0.30), speeds_mps=(0.0, 0.6, 1.0, 1.2),
        reps_per_cell=6, seed=99, true_table=true_tbl,
    )
    fit_tbl, _ = fat.fit_aero_calibration(clean_samples)
    check('无噪网格下精确恢复 c_μ(0.10/0.20/0.30) 与静态偏置 b_0',
          abs(fit_tbl.mean_coeff_by_mass[0.10] - 0.050) < 1e-4
          and abs(fit_tbl.mean_coeff_by_mass[0.30] - 0.018) < 1e-4
          and abs(fit_tbl.static_bias_xy[0] - 0.012) < 1e-4
          and abs(fit_tbl.static_bias_xy[1] + 0.007) < 1e-4,
          f'c_mu={fit_tbl.mean_coeff_by_mass}, bias={fit_tbl.static_bias_xy}')

    # 兼容 p_gt / p_ballistic 坐标列格式 CSV
    alt_csv = tmp / 'alt_mocap.csv'
    with alt_csv.open('w', encoding='utf-8', newline='') as f:
        w = csv.writer(f)
        w.writerow(['mass_g', 'vx_mps', 'vy_mps', 'p_ballistic_x', 'p_ballistic_y', 'p_gt_x', 'p_gt_y'])
        w.writerow([100, 1.0, 0.0, 2.00, 0.50, 1.95, 0.50])
        w.writerow([100, 0.0, 0.0, 2.00, 0.50, 2.00, 0.50])
    alt_samples = fat.load_drop_csv(alt_csv)
    check('支持 mass_g + p_gt/p_ballistic 坐标格式 CSV 解析',
          len(alt_samples) == 2 and abs(alt_samples[0].mass_kg - 0.10) < 1e-6 and abs(alt_samples[0].dx_m + 0.05) < 1e-6)

    aero_json = tmp / 'aero_out.json'
    aero_yaml = tmp / 'aero_out.yaml'
    aero_csv = tmp / 'aero_mock.csv'
    aero_fig = tmp / 'fig_aero'
    rc_aero = fat.main([
        '--mock', '--reps-per-cell', '10', '--seed', '19',
        '--out-json', str(aero_json), '--out-yaml', str(aero_yaml),
        '--out-csv', str(aero_csv), '--out-fig', str(aero_fig),
    ])
    loaded_tbl = cc.AeroCalibrationTable.from_file(aero_json)
    loaded_tbl_y = cc.AeroCalibrationTable.from_file(aero_yaml)
    check('fit_aero_table --mock 退出码 0 且导出的 JSON/YAML 可被 AeroCalibrationTable 直接加载',
          rc_aero == 0 and loaded_tbl.to_dict() == loaded_tbl_y.to_dict()
          and loaded_tbl.sigma_aero(0.10) > loaded_tbl.sigma_aero(0.30) > 0.0)
    check('fit_aero_table 生成 PNG 与 PDF 预览图',
          aero_fig.with_suffix('.png').stat().st_size > 5000
          and aero_fig.with_suffix('.pdf').stat().st_size > 5000)

print()
if FAIL:
    print(f'❌ {len(FAIL)} 项失败: {", ".join(FAIL)}')
    sys.exit(1)
print('✅ test_bench_calibration 全部通过')
