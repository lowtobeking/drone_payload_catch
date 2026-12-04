#!/usr/bin/env python3
"""keepout.py —— 速度级 CBF 防碰（C5）与安全投影（无 ROS 依赖）。

包含两套安全投影（均保持零 ROS 依赖、毫秒级闭式求解）：
1. 经典球形速度级 CBF（`cbf_bound` / `project_cbf`，保留兼容旧对照与外部基线）：
   h(r)=‖r‖²−d_safe²，r=p_A−p_B，条件 r·v_B ≤ r·v_A + (α/2)h。
2. 论文升级版（docs/PAPER_SPEC.md §3.5）：**单边延迟 + 速度前向预测 + 分轴各向异性椭球延迟鲁棒 CBF**
   (`ellipsoid_error_bounds` / `project_ellipsoid_cbf` / `project_room_fence_cbf`)：
   - 权重矩阵 P = diag(1/a², 1/a², 1/c²)（默认 a=0.70m, c=1.10m）；
   - 误差仅来自 A 机延迟数传包，一阶速度前向预测把误差压至二阶加速度项 ½ a_max d²；
   - 闭式障碍收紧 Δ_h(ρ_E) = 2ρ_E + ρ_E²；
   - 分轴导数放缩 Δ_ḣ 避免水平机动界污染垂向约束，彻底根除 Δz∈[1.35,1.55]m 对正死锁。
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, Optional, Sequence, Tuple

import numpy as np


def cbf_bound(r, v_other, h, alpha):
    """B 的约束右端 c： r·v_B ≤ c。"""
    return float(np.dot(r, v_other)) + 0.5 * alpha * h


def hard_floor(v_sp, r, d_warn, d_emerg):
    """硬碰撞地板（3D）：太近就**去掉朝对方的速度分量**（不再接近）。

    `r` = 对方位置 − 自身位置（指向对方）。返回 `(v, level)`，level ∈ ok|warn|emerg。
    与 CBF/排斥互补：那些是软约束，这是“最后一闸”——尤其在估计跳变/异常机动时。
    """
    v = np.asarray(v_sp, float).copy()
    d = float(np.linalg.norm(r))
    if d >= d_warn or d < 1e-9:
        return v, 'ok'
    u = np.asarray(r, float) / d
    v_in = float(v @ u)
    if v_in > 0.0:                     # 有朝对方的分量 → 剔除
        v = v - v_in * u
    return v, ('emerg' if d <= d_emerg else 'warn')


def project_cbf(v_nom, r, c, v_max):
    """精确投影到 {r·v ≤ c} ∩ {‖v‖≤v_max}（闭式）。"""
    v = np.asarray(v_nom, float).copy()
    n = float(np.linalg.norm(v))
    if n > v_max and n > 1e-12:
        v *= v_max / n
    rn = float(np.linalg.norm(r))
    if rn < 1e-12:
        return v
    if float(r @ v) <= c:              # 已满足
        return v
    e = r / rn
    c_e = c / rn
    if c_e < -v_max:                   # 不可行：取最接近的球面点（尽力）
        return -v_max * e
    perp = v - float(v @ e) * e
    w_max = float(np.sqrt(max(0.0, v_max ** 2 - c_e ** 2)))
    nw = float(np.linalg.norm(perp))
    w = perp if (nw <= w_max or nw < 1e-12) else perp * (w_max / nw)
    return c_e * e + w


# ==============================================================================
# 论文 §3.5：基于速度前向预测的分轴各向异性椭球延迟鲁棒 CBF
# ==============================================================================

@dataclass(frozen=True)
class EllipsoidCBFParams:
    """椭球安全区与延迟鲁棒参数（与 docs/PAPER_SPEC.md §3.5 对齐）。"""
    a: float = 0.70          # 水平安全半轴 (m)
    c: float = 1.10          # 垂向安全半轴 (m)
    a_xy_max: float = 3.0    # A 机水平最大机动加速度界 (m/s²)
    a_z_max: float = 2.0     # A 机垂向最大机动加速度界 (m/s²)
    alpha: float = 1.5       # CBF 衰减增益 (1/s)
    v_max: float = 5.0       # B 机速度范数上限 (m/s)


def max_state_age(
    d_max: float,
    tx_period_s: float = 0.0,
    max_consec_drops: int = 0,
) -> float:
    """计算计入采样保持周期与连续丢包后的最大有效状态年龄 τ_age^max = d_max + (k_max + 1)·T_s。"""
    d = max(0.0, float(d_max))
    ts = max(0.0, float(tx_period_s))
    k = max(0, int(max_consec_drops))
    return d + (k + 1) * ts if ts > 0.0 else d


def ellipsoid_error_bounds(
    d_max: float,
    a: float = 0.70,
    c: float = 1.10,
    a_xy_max: float = 3.0,
    a_z_max: float = 2.0,
) -> Tuple[float, float]:
    """计算椭球归一化空间下的二阶位置误差界 ρ_E 与一阶速度误差界 ρ_v。

    注：当存在离散采样周期 T_s 与连续丢包 k_max 时，调用方应传入 τ_age^max = max_state_age(d_max, T_s, k_max)。
    """
    d = max(0.0, float(d_max))
    a = max(float(a), 1e-6)
    c = max(float(c), 1e-6)
    e_r_xy = 0.5 * max(0.0, float(a_xy_max)) * d * d
    e_r_z = 0.5 * max(0.0, float(a_z_max)) * d * d
    e_v_xy = max(0.0, float(a_xy_max)) * d
    e_v_z = max(0.0, float(a_z_max)) * d
    rho_e = math.hypot(e_r_xy / a, e_r_z / c)
    rho_v = math.hypot(e_v_xy / a, e_v_z / c)
    return rho_e, rho_v


def ellipsoid_tightening(rho_e: float) -> float:
    """闭式障碍收紧量 Δ_h(ρ_E) = (1 + ρ_E)² - 1 = 2ρ_E + ρ_E²。"""
    r = max(0.0, float(rho_e))
    return 2.0 * r + r * r


def project_ellipsoid_cbf(
    v_nom: Sequence[float],
    p_a_del: Sequence[float],
    v_a_del: Sequence[float],
    p_b: Sequence[float],
    age_tau: float,
    d_max: float,
    a: float = 0.70,
    c: float = 1.10,
    a_xy_max: float = 3.0,
    a_z_max: float = 2.0,
    alpha: float = 1.5,
    v_max: float = 5.0,
    v_b_bound: Optional[float] = None,
    tx_period_s: float = 0.0,
    max_consec_drops: int = 0,
) -> Tuple[np.ndarray, Dict[str, float]]:
    """速度前向预测 + 分轴各向异性椭球延迟鲁棒 CBF（闭式解析投影 + 超龄安全退避）。

    当 `tx_period_s > 0` 时，自动按最大有效状态年龄 τ_age^max = d_max + (k_max + 1)·T_s 收紧屏障；
    若实时包龄 `age_tau > τ_age^max`，触发超龄安全退避（`stale=1.0`，返回零速悬停）。
    坐标约定：支持任意一致的 3D 笛卡尔系（NED 或 ENU），第 0/1 轴为水平，第 2 轴为垂向。
    返回 `(v_safe, info)`，其中 `info` 含 `h_rob`, `rho_e`, `c_eff`, `delta_h`, `delta_h_dot`, `active`, `stale`, `tau_age_max`。
    """
    v_nom_arr = np.asarray(v_nom, float).reshape(3)
    p_a = np.asarray(p_a_del, float).reshape(3)
    v_a = np.asarray(v_a_del, float).reshape(3)
    p_b_arr = np.asarray(p_b, float).reshape(3)

    tau_age_max = max_state_age(d_max, tx_period_s=tx_period_s, max_consec_drops=max_consec_drops)
    raw_age = max(0.0, float(age_tau))
    stale = bool(tau_age_max > 0.0 and raw_age > tau_age_max + 1e-9)
    tau = min(raw_age, tau_age_max) if tau_age_max > 0.0 else 0.0
    p_a_hat = p_a + v_a * tau
    r_hat = p_a_hat - p_b_arr

    a = max(float(a), 1e-6)
    c = max(float(c), 1e-6)
    p_diag = np.array([1.0 / (a * a), 1.0 / (a * a), 1.0 / (c * c)], dtype=float)
    p_sqrt = np.array([1.0 / a, 1.0 / a, 1.0 / c], dtype=float)

    rho_e, rho_v = ellipsoid_error_bounds(tau_age_max, a=a, c=c, a_xy_max=a_xy_max, a_z_max=a_z_max)
    delta_h = ellipsoid_tightening(rho_e)
    h_nom = float(np.sum(p_diag * r_hat * r_hat)) - 1.0
    h_rob = h_nom - delta_h

    # 分轴各向异性导数扰动上界 Δ_ḣ（使用 τ_age^max，避免采样保持期间低估误差界）
    term_axis = 2.0 * (
        ((abs(r_hat[0]) + abs(r_hat[1])) / (a * a)) * max(0.0, float(a_xy_max)) * tau_age_max
        + (abs(r_hat[2]) / (c * c)) * max(0.0, float(a_z_max)) * tau_age_max
    )
    vb_cap = float(v_max if v_b_bound is None else min(v_max, max(0.0, v_b_bound)))
    vb_norm_p = vb_cap / min(a, c)
    va_norm_p = float(np.linalg.norm(p_sqrt * v_a))
    term_cross = 2.0 * rho_e * (va_norm_p + vb_norm_p + rho_v)
    delta_h_dot = term_axis + term_cross

    if stale:
        # 超龄熔断：包龄超过 τ_age^max 时不再信任预测位姿，指令零速安全悬停等待重连/中止
        v_safe = np.zeros(3, dtype=float)
        active = True
    else:
        n = 2.0 * p_diag * r_hat
        b_rob = 2.0 * float(np.dot(r_hat, p_diag * v_a)) + float(alpha) * h_rob - delta_h_dot
        v_safe = project_cbf(v_nom_arr, n, b_rob, float(v_max))
        active = bool(float(np.linalg.norm(v_safe - v_nom_arr)) > 1e-9)

    info = {
        'h_nom': h_nom,
        'h_rob': h_rob,
        'rho_e': rho_e,
        'rho_v': rho_v,
        'c_eff': c * (1.0 + rho_e),
        'a_eff': a * (1.0 + rho_e),
        'delta_h': delta_h,
        'delta_h_dot': delta_h_dot,
        'active': float(active),
        'stale': float(stale),
        'tau_age_max': tau_age_max,
    }
    return v_safe, info


def project_room_fence_cbf(
    v_nom: Sequence[float],
    p_ned: Sequence[float],
    x_bounds: Tuple[float, float],
    y_bounds: Tuple[float, float],
    z_bounds: Tuple[float, float],
    alpha: float = 1.5,
    v_max: float = 5.0,
) -> np.ndarray:
    """室内长/宽/高 6 平面静态 CBF 护栏（NED：z_bounds=(z_ceil_ned, z_floor_ned)，z_ceil < z_floor）。"""
    v = np.asarray(v_nom, float).reshape(3).copy()
    p = np.asarray(p_ned, float).reshape(3)
    bounds = (x_bounds, y_bounds, z_bounds)
    for axis, (lo, hi) in enumerate(bounds):
        if lo >= hi:
            continue
        # 下界 h = p - lo ≥ 0 ⇒ v ≥ -α (p - lo)
        v_min = -alpha * (p[axis] - lo)
        # 上界 h = hi - p ≥ 0 ⇒ v ≤  α (hi - p)
        v_max_ax = alpha * (hi - p[axis])
        if v[axis] < v_min:
            v[axis] = v_min
        if v[axis] > v_max_ax:
            v[axis] = v_max_ax
    n = float(np.linalg.norm(v))
    if n > v_max and n > 1e-12:
        v *= v_max / n
    return v


def _selftest() -> bool:
    rho_e, _ = ellipsoid_error_bounds(0.20, a=0.70, c=1.10, a_xy_max=3.0, a_z_max=2.0)
    assert abs(rho_e - 0.0931) < 1e-3, f'unexpected rho_e={rho_e}'
    assert abs(1.10 * (1.0 + rho_e) - 1.202) < 5e-3
    # 平飞对正 Δz=1.45m（NED: p_A.z=-3.25, p_B.z=-1.80）下，合理垂向加速度界不触发下压死锁
    v_safe, info = project_ellipsoid_cbf(
        v_nom=[1.0, 0.0, 0.0],
        p_a_del=[0.0, 0.0, -3.25],
        v_a_del=[1.0, 0.0, 0.0],
        p_b=[0.20, 0.0, -1.80],
        age_tau=0.20,
        d_max=0.20,
        a_xy_max=1.5,
        a_z_max=0.5,
        v_b_bound=1.5,
    )
    assert info['h_rob'] > 0.0 and abs(v_safe[2]) < 1e-9, f'unexpected deflection: {v_safe}, {info}'
    # 状态年龄上界与超龄安全退避自测
    assert abs(max_state_age(0.20, tx_period_s=0.05, max_consec_drops=0) - 0.25) < 1e-9
    v_stale, info_stale = project_ellipsoid_cbf(
        v_nom=[1.0, 0.0, 0.0],
        p_a_del=[0.0, 0.0, -3.25],
        v_a_del=[1.0, 0.0, 0.0],
        p_b=[0.20, 0.0, -1.80],
        age_tau=0.31,
        d_max=0.20,
        tx_period_s=0.05,
    )
    assert info_stale['stale'] == 1.0 and float(np.linalg.norm(v_stale)) == 0.0
    print(f'keepout 自测通过 (rho_e={rho_e:.4f}, c_eff={info["c_eff"]:.3f}m)')
    return True


if __name__ == '__main__':
    raise SystemExit(0 if _selftest() else 1)
