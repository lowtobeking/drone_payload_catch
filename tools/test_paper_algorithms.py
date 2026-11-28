#!/usr/bin/env python3
"""test_paper_algorithms.py —— 论文核心升级模块（C1–C5）离线单元测试（零 ROS 依赖）。

覆盖：
1. C5/T2–T3 分轴椭球速度前向预测延迟鲁棒 CBF（数值无死锁校验 + 延迟下前向不变性 + 6 平面围栏）；
2. C1/T1 下洗流均值-方差正交分解 + 两层物理 σ_m 精确 Rice 证书；
3. C3/C4 RLS 在线质量辨识（100–500 g 收敛精度 < 20 g）、自适应间距、双向推力前馈与变导纳参数；
4. C2 44 字节定长数传协议（CRC16、K=5 突发冗余、seq_id 幂等去重、20% 丢包下到达率与时序边界）。
"""
from __future__ import annotations

import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from payload_catch import coord_cert as cc        # noqa: E402
from payload_catch import keepout as ko           # noqa: E402
from payload_catch import mass_estimator as me    # noqa: E402
from payload_catch import telemetry_codec as tc   # noqa: E402

FAIL = []


def check(name: str, cond: bool, detail: str = '') -> None:
    print(f'  {"✅" if cond else "❌"} {name}' + (f'  {detail}' if detail else ''))
    if not cond:
        FAIL.append(name)


print('=== 1. C5/T3 分轴椭球预测 CBF 数值与无死锁校验 ===')
rho20, _ = ko.ellipsoid_error_bounds(0.20, a=0.70, c=1.10, a_xy_max=3.0, a_z_max=2.0)
rho25, _ = ko.ellipsoid_error_bounds(0.25, a=0.70, c=1.10, a_xy_max=3.0, a_z_max=2.0)
check('d=0.20s 时 ρ_E ≈ 0.093, c_eff ≈ 1.20m', abs(rho20 - 0.0931) < 1e-3 and abs(1.10 * (1 + rho20) - 1.202) < 5e-3,
      f'rho={rho20:.4f}, c_eff={1.1*(1+rho20):.3f}')
check('d=0.25s 时 ρ_E ≈ 0.146, c_eff ≈ 1.26m < 1.35m', abs(rho25 - 0.1455) < 1e-3 and 1.10 * (1 + rho25) < 1.35,
      f'rho={rho25:.4f}, c_eff={1.1*(1+rho25):.3f}')
check('闭式 Δ_h(ρ_E) = 2ρ_E + ρ_E²', abs(ko.ellipsoid_tightening(0.1) - 0.21) < 1e-12)

# 上下平飞编队（Δz=1.35m, d=0.20s, v_A=1.0 m/s）：不应触发死锁下压
v_safe, info = ko.project_ellipsoid_cbf(
    v_nom=[1.0, 0.0, 0.0],
    p_a_del=[0.0, 0.0, -3.15],
    v_a_del=[1.0, 0.0, 0.0],
    p_b=[0.20, 0.0, -1.80],
    age_tau=0.20,
    d_max=0.20,
    a=0.70, c=1.10, a_xy_max=1.5, a_z_max=0.4, alpha=1.5, v_max=5.0, v_b_bound=1.5,
)
check('Δz=1.35m 同速编队对正无死锁 (vz≈0)', info['h_rob'] > 0.0 and abs(v_safe[2]) < 1e-9,
      f'h_rob={info["h_rob"]:.3f}, v_safe={v_safe.round(3)}')

# 延迟状态前向不变性仿真：B 企图直线撞向运动中的 A（通信延迟 d=0.20s）
dt = 0.005
d_sim = 0.20
delay_steps = int(round(d_sim / dt))
p_a = np.array([0.0, 0.0, -3.20])
v_a = np.array([0.8, 0.0, 0.0])
p_b = np.array([1.8, 0.0, -3.20])
hist_a = [(p_a.copy(), v_a.copy())] * (delay_steps + 1)
min_h_true = 1e9
for k in range(600):
    t = k * dt
    acc_a = np.array([0.5 * math.sin(2.0 * t), 0.0, 0.2 * math.cos(2.0 * t)])
    v_a = v_a + acc_a * dt
    p_a = p_a + v_a * dt
    hist_a.append((p_a.copy(), v_a.copy()))
    p_a_del, v_a_del = hist_a[-(delay_steps + 1)]
    # B 恶意全速朝 A 冲撞
    dir_to_a = p_a_del - p_b
    v_nom = 2.0 * dir_to_a / max(float(np.linalg.norm(dir_to_a)), 1e-6)
    v_b, _ = ko.project_ellipsoid_cbf(
        v_nom, p_a_del, v_a_del, p_b, age_tau=d_sim, d_max=d_sim,
        a=0.70, c=1.10, a_xy_max=1.5, a_z_max=0.5, alpha=2.0, v_max=3.0, v_b_bound=2.5,
    )
    p_b = p_b + v_b * dt
    r_true = p_a - p_b
    h_true = (r_true[0] ** 2 + r_true[1] ** 2) / (0.70 ** 2) + (r_true[2] ** 2) / (1.10 ** 2) - 1.0
    min_h_true = min(min_h_true, float(h_true))
check('延迟 d=0.20s 下真实椭球安全集严格前向不变 (min h ≥ 0)', min_h_true >= -1e-3,
      f'min_h_true={min_h_true:.4f}')

# 6 平面室内围栏 CBF
v_fence = ko.project_room_fence_cbf([3.0, 0.0, -2.0], [4.45, 0.0, -3.95], (-4.5, 4.5), (-3.0, 3.0), (-4.0, -0.5), alpha=2.0)
check('室内 6 平面围栏 CBF 抑制撞墙与撞顶', v_fence[0] <= 0.11 and v_fence[2] >= -0.11, f'v_fence={v_fence.round(3)}')


print('\n=== 2. C1/T1 下洗流均值-方差解耦与两层物理 σ_m ===')
tbl = cc.AeroCalibrationTable()
mu_100 = tbl.mean_drift_xy(0.10, [1.0, 0.0])
mu_500 = tbl.mean_drift_xy(0.50, [1.0, 0.0])
check('轻载 100g 气动均值飘移大于重载 500g', abs(mu_100[0]) > abs(mu_500[0]) > 0.0,
      f'mu100={mu_100[0]:.3f}m, mu500={mu_500[0]:.3f}m')
check('轻载 100g 随机散布方差大于重载 500g', tbl.sigma_aero(0.10) > tbl.sigma_aero(0.50) > 0.0)
T_phys, sm_phys = cc.cert_threshold_physical(0.05, 0.22, 0.04, mass_kg=0.20, v_a=1.0, sigma_rel_eff=0.002, aero_table=tbl)
T_abs, sm_abs = cc.cert_threshold_physical(0.05, 0.22, 0.04, mass_kg=0.20, v_a=1.0, use_abs_sigma=True, sigma_abs=0.212, aero_table=tbl)
check('动捕两层物理 σ_m 可认证且 T>0', T_phys > 0.04 and sm_phys < 0.07, f'T={T_phys:.3f}m, σ_m={sm_phys:.3f}m')
check('误用绝对 σ_abs=0.212 触发不可行 T=0', T_abs == 0.0 and sm_abs >= 0.212, f'T_abs={T_abs:.3f}m')


print('\n=== 3. C3/C4 RLS 质量辨识、自适应间距与双向推力前馈 ===')
rng = np.random.default_rng(42)
for m_true in (0.10, 0.20, 0.30, 0.50):
    est = me.RLSMassEstimator(m0_kg=2.0, forgetting=0.95)
    for _ in range(25):  # 0.5s @ 50Hz
        az = float(rng.normal(0.0, 0.2))
        roll = float(rng.normal(0.0, 0.04))
        thrust = (2.0 + m_true) * (me.G - az) / math.cos(roll) + float(rng.normal(0.0, 0.12))
        est.update(thrust, az, roll_rad=roll, pitch_rad=0.0)
    err_g = abs(est.m_hat - m_true) * 1000.0
    check(f'RLS 0.5s 辨识 {int(m_true*1000)}g 误差 < 20g', est.converged and err_g < 20.0,
          f'm̂={est.m_hat*1000:.1f}g (err={err_g:.1f}g)')

check('自适应间距 Δz(0.10)=1.55m, Δz(0.30)=1.45m, Δz(0.50)=1.35m',
      abs(me.adaptive_vertical_gap(0.10) - 1.55) < 1e-9
      and abs(me.adaptive_vertical_gap(0.30) - 1.45) < 1e-9
      and abs(me.adaptive_vertical_gap(0.50) - 1.35) < 1e-9)
ff_a = me.weight_loss_ff_accel_ned(0.50, m0_kg=2.0)
ff_b = me.catch_ff_accel_ned(0.50, m0_kg=2.0)
check('A 机 500g 失重前馈向下 +2.45m/s² (NED)', abs(ff_a[2] - 2.4525) < 1e-3, f'ff_a={ff_a[2]:.3f}')
check('B 机 500g 触网前馈向上 -1.96m/s² (NED)', abs(ff_b[2] + 1.962) < 1e-3, f'ff_b={ff_b[2]:.3f}')


print('\n=== 4. C2 44B 数传协议、K=5 突发冗余与 20% 丢包压力测试 ===')
tx = tc.BurstRedundancySender(k_burst=5, burst_dt_s=0.03)
fifo = tc.DelayDropFIFO(delay_s=0.12, jitter_s=0.02, drop_prob=0.20, seed=123)
rx = tc.IdempotentReceiver()
delivered_events = 0
n_trials = 200
for trial in range(n_trials):
    t0 = trial * 1.0
    f = tx.trigger_event(t0, tc.MSG_COMMIT, 3, (0.0, 0.0, -3.25), (1.0, 0.0, 0.0), 0.30, 0.40)
    assert len(f) == tc.FRAME_SIZE == 44
    fifo.push(f, t0)
    for k in range(1, 5):
        fk = tx.poll_burst(t0 + k * 0.03 + 1e-4)
        if fk is not None:
            fifo.push(fk, t0 + k * 0.03)
    got_new = 0
    for raw in fifo.pop_ready(t0 + 0.50):
        pkt, _, is_new = rx.receive(raw, t0 + 0.25)
        if pkt is not None and is_new:
            got_new += 1
    if got_new == 1:
        delivered_events += 1
check('20% 丢包下 K=5 突发冗余事件可靠到达率 ≥ 99% 且严格幂等', delivered_events >= 198,
      f'{delivered_events}/{n_trials}, dup_ignored={rx.dup_event_count}')
check('闭式释放提前量边界 release_lead > 0.37s (d=0.20, τ=0.06, burst=0.12)',
      abs(tc.required_release_lead(0.20, 0.06, 0.12, 0.05) - 0.37) < 1e-9)

print()
if FAIL:
    print(f'❌ {len(FAIL)} 项失败: {", ".join(FAIL)}')
    sys.exit(1)
print('✅ test_paper_algorithms 全部通过')
