#!/usr/bin/env python3
"""mass_estimator.py —— 在线载荷质量辨识（RLS）、质量自适应间距与变阻抗参数映射（零 ROS 依赖）。

对应 docs/PAPER_SPEC.md §3.3 & §3.4：
1. A 机进场平飞/爬升阶段，由垂向动力学（NED：z 向下为正）：
       f_{T,A} · cos(roll) · cos(pitch) = (M_0 + m_p) · (g - a_{A,z,ned})
   采用带遗忘因子的递推最小二乘（RLS）在 ~0.5 s 内估计未知载荷质量 m_hat ∈ [0.1, 0.5] kg。
2. 质量自适应交接垂向间距 Δz(m_hat) = 1.55 - 0.50 * (m_hat - 0.10) ∈ [1.35, 1.55] m。
3. 双向推力前馈加速度（NED）：
   - A 机脱扣失重抑制：a_ff_A = [0, 0, +(m_hat / M_0) * g]
   - B 机触网重力补偿：a_ff_B = [0, 0, -(m_hat / (M_0 + m_hat)) * g]
4. B 机先验质量整定的垂向导纳/阻抗刚度 K_d(m_hat) 与阻尼 D_d(m_hat)。
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Tuple

import numpy as np

G = 9.81


@dataclass
class AdmittanceProfile:
    """B 机垂向顺应软接阻抗与前馈参数。"""
    k_d: float            # 虚拟刚度 (N/m 或归一化 1/s² 对应增益)
    d_d: float            # 虚拟阻尼 (N·s/m)
    a_dive: float         # 温和下潜加速度 (m/s²)
    ff_accel_ned_z: float # 触网瞬间向上推力前馈（NED 负值, m/s²）


class RLSMassEstimator:
    """带遗忘因子的标量递推最小二乘（RLS）在线载荷质量估计器。"""

    def __init__(
        self,
        m0_kg: float = 2.0,
        m_min: float = 0.0,
        m_max: float = 0.60,
        forgetting: float = 0.96,
        init_m_hat: float = 0.20,
        init_p: float = 0.5,
        min_samples: int = 12,
        conv_p_thresh: float = 0.02,
        g: float = G,
    ):
        self.m0 = float(m0_kg)
        self.m_min = float(m_min)
        self.m_max = float(m_max)
        self.lam = float(forgetting)
        self._init_m_hat = float(init_m_hat)
        self._init_p = float(init_p)
        self.min_samples = int(min_samples)
        self.conv_p_thresh = float(conv_p_thresh)
        self.g = float(g)
        self.reset()

    def reset(self) -> None:
        self.m_tot = self.m0 + self._init_m_hat
        self.P = self._init_p
        self.n_samples = 0

    @property
    def m_hat(self) -> float:
        return float(max(self.m_min, min(self.m_max, self.m_tot - self.m0)))

    @property
    def converged(self) -> bool:
        return self.n_samples >= self.min_samples and self.P <= self.conv_p_thresh

    def update(
        self,
        thrust_n: float,
        accel_ned_z: float,
        roll_rad: float = 0.0,
        pitch_rad: float = 0.0,
    ) -> float:
        """输入总推力 (N)、机体系/世界系 NED 垂向加速度 a_z (向下为正) 及滚转/俯仰角，返回 m_hat (kg)。"""
        cos_tilt = math.cos(float(roll_rad)) * math.cos(float(pitch_rad))
        if cos_tilt < 0.5:
            return self.m_hat
        # 回归量 phi = g - a_z_ned（向上净支撑加速度，悬停时 ≈ g）
        phi = self.g - float(accel_ned_z)
        if phi < 3.0:
            return self.m_hat
        y = float(thrust_n) * cos_tilt
        # 标量 RLS 更新
        denom = self.lam + self.P * phi * phi
        K = (self.P * phi) / max(denom, 1e-9)
        err = y - phi * self.m_tot
        self.m_tot = self.m_tot + K * err
        self.m_tot = max(self.m0 + self.m_min, min(self.m0 + self.m_max, self.m_tot))
        self.P = (1.0 - K * phi) * self.P / self.lam
        self.n_samples += 1
        return self.m_hat

    def update_from_hover_throttle(
        self,
        throttle_norm: float,
        hover_throttle_empty: float,
        accel_ned_z: float = 0.0,
        roll_rad: float = 0.0,
        pitch_rad: float = 0.0,
        thrust_exponent: float = 1.0,
    ) -> float:
        """无力传感器/电调转速时，利用标定空载悬停油门推算总推力并更新 RLS。

        假设 T(u) = (M_0 * g) * (u / u_hover_empty)^thrust_exponent。
        """
        u0 = max(float(hover_throttle_empty), 1e-3)
        u = max(0.0, float(throttle_norm))
        thrust_n = (self.m0 * self.g) * ((u / u0) ** float(thrust_exponent))
        return self.update(thrust_n, accel_ned_z, roll_rad, pitch_rad)


def adaptive_vertical_gap(
    m_hat: float,
    gap_light: float = 1.55,
    gap_heavy: float = 1.35,
    m_light: float = 0.10,
    m_heavy: float = 0.50,
) -> float:
    """论文 §3.4 质量自适应垂向间距 Δz(m_hat) = 1.55 - 0.50*(m_hat - 0.10) ∈ [1.35, 1.55] m。"""
    m = max(m_light, min(m_heavy, float(m_hat)))
    frac = (m - m_light) / max(m_heavy - m_light, 1e-6)
    return float(gap_light + frac * (gap_heavy - gap_light))


def weight_loss_ff_accel_ned(m_hat: float, m0_kg: float = 2.0, g: float = G) -> np.ndarray:
    """A 机脱扣失重前馈加速度（NED：+z 向下，抵消向上窜高反冲 a_jump = (m_p/M_0)g）。"""
    m = max(0.0, float(m_hat))
    return np.array([0.0, 0.0, (m / max(float(m0_kg), 1e-3)) * float(g)], dtype=float)


def catch_ff_accel_ned(m_hat: float, m0_kg: float = 2.0, g: float = G) -> np.ndarray:
    """B 机触网瞬间推力前馈加速度（NED：-z 向上，补偿新增载荷稳态重力）。"""
    m = max(0.0, float(m_hat))
    return np.array([0.0, 0.0, -(m / max(float(m0_kg) + m, 1e-3)) * float(g)], dtype=float)


def admittance_profile(m_hat: float, m0_kg: float = 2.0, g: float = G) -> AdmittanceProfile:
    """依据先验质量 m_hat 提前整定 B 机垂向软接导纳参数（docs/PAPER_SPEC.md §3.4 & §4.1）。

    - 轻载 (0.10 kg)：较高刚度 K_d=18.0、阻尼 D_d=8.5、温和下潜 a_dive=1.5 m/s²；
    - 重载 (0.50 kg)：较低刚度 K_d=9.0、高阻尼 D_d=13.5、下潜 a_dive=1.6 m/s²。
    """
    m = max(0.10, min(0.50, float(m_hat)))
    frac = (m - 0.10) / 0.40
    k_d = 18.0 - 9.0 * frac
    d_d = 8.5 + 5.0 * frac
    a_dive = 1.5 + 0.1 * frac
    ff_z = float(catch_ff_accel_ned(m, m0_kg=m0_kg, g=g)[2])
    return AdmittanceProfile(k_d=k_d, d_d=d_d, a_dive=a_dive, ff_accel_ned_z=ff_z)


def compute_admittance_vz(
    z_err_ned: float,
    vz_ned: float,
    m_hat: float,
    m0_kg: float = 2.0,
    max_vz: float = 2.0,
) -> Tuple[float, float]:
    """根据当前垂向误差与速度，计算软接导纳目标速度 vz_sp 与前馈加速度 az_ff（均在 NED）。"""
    prof = admittance_profile(m_hat, m0_kg=m0_kg)
    m_tot = max(m0_kg + max(0.0, float(m_hat)), 1e-3)
    # 阻尼弹簧期望垂向加速度（NED）：a = (K_d * z_err - D_d * vz) / m_tot
    az_cmd = (prof.k_d * float(z_err_ned) - prof.d_d * float(vz_ned)) / m_tot
    vz_sp = max(-max_vz, min(max_vz, float(vz_ned) + az_cmd * 0.15))
    return vz_sp, prof.ff_accel_ned_z


def _selftest() -> bool:
    rng = np.random.default_rng(7)
    est = RLSMassEstimator(m0_kg=2.0, forgetting=0.95)
    m_true = 0.35
    for _ in range(30):  # 0.6s @ 50Hz
        az = float(rng.normal(0.0, 0.25))
        tilt = float(rng.normal(0.0, 0.04))
        thrust = (2.0 + m_true) * (G - az) / math.cos(tilt) + float(rng.normal(0.0, 0.15))
        est.update(thrust, az, roll_rad=tilt, pitch_rad=0.0)
    assert est.converged and abs(est.m_hat - m_true) < 0.02, f'm_hat={est.m_hat}, P={est.P}'
    assert abs(adaptive_vertical_gap(0.10) - 1.55) < 1e-9
    assert abs(adaptive_vertical_gap(0.30) - 1.45) < 1e-9
    assert abs(adaptive_vertical_gap(0.50) - 1.35) < 1e-9
    p_light = admittance_profile(0.10)
    p_heavy = admittance_profile(0.50)
    assert p_light.k_d > p_heavy.k_d and p_heavy.d_d > p_light.d_d
    print(f'mass_estimator 自测通过 (真值={m_true:.3f}kg → 估计={est.m_hat:.3f}kg, P={est.P:.4f})')
    return True


if __name__ == '__main__':
    raise SystemExit(0 if _selftest() else 1)
