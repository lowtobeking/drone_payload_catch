#!/usr/bin/env python3
"""coord_cert.py —— 捕获概率证书（C1）核心数学（无 ROS 依赖，可离线/节点共用）。

二维水平脱靶  m ~ N(μ, σ_m² I₂)，‖m‖ 服从 Rice 分布（等价非中心卡方 df=2）。
  P(‖m‖ ≤ R) = F_ncx2((R/σ)²; 2, (μ/σ)²) = 1 - Q₁(μ/σ, R/σ)

论文升级（docs/PAPER_SPEC.md §3.1）：
1. 下洗流扰动正交分解（`AeroCalibrationTable`）：
   Δp_aero = μ_aero(m_hat, v_A) + η_aero,  η_aero ~ N(0, σ_aero(m_hat)² I₂)
   确定性均值飘移 μ_aero 送入 C3 意图预测做前馈消偏，零均值方差 σ_aero² 并入 C1 Rice 证书。
2. 两层合成不确定度模型（`composite_sigma`）：
   σ_m(m_hat, v_A) = √(σ_rel_eff² + σ_track² + (v_A·σ_τ_servo)² + σ_aero(m_hat)²)
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, Mapping, Sequence, Tuple, Union

import numpy as np

try:
    from scipy.stats import ncx2
    from scipy.optimize import brentq
    HAVE_SCIPY = True
except Exception:  # noqa: BLE001
    HAVE_SCIPY = False


def k_chernoff(eps: float) -> float:
    """Chernoff 界系数 k(ε)=√(2 ln(1/ε))。"""
    return math.sqrt(2.0 * math.log(1.0 / eps))


def eps_of_k(k: float) -> float:
    """给定系数 k 对应的保证水平 ε=exp(−k²/2)（揭示旧启发式的实际保证）。"""
    return math.exp(-0.5 * k * k)


def capture_prob(R: float, mu: float, sigma: float) -> float:
    """P(‖m‖ ≤ R)，m~N(μ, σ²I₂)。"""
    if sigma <= 0.0:
        return 1.0 if mu <= R else 0.0
    if not HAVE_SCIPY:
        return 1.0 - math.exp(-(max(R - mu, 0.0) ** 2) / (2.0 * sigma * sigma))
    return float(ncx2.cdf((R / sigma) ** 2, df=2, nc=(mu / sigma) ** 2))


def T_exact(eps: float, R: float, sigma_m: float) -> float:
    """精确阈值 T（μ=T 时 P(‖m‖≤R)=1−ε）；不可达返回 0（无法认证）。"""
    if R <= 0.0 or sigma_m <= 0.0:
        return 0.0
    if not HAVE_SCIPY:
        return max(0.0, R - k_chernoff(eps) * sigma_m)
    f = lambda T: capture_prob(R, T, sigma_m) - (1.0 - eps)   # noqa: E731（关于 T 递减）
    if f(0.0) <= 0.0:
        return 0.0
    return float(brentq(f, 0.0, R))


def cert_threshold(mode: str, eps: float, r_eff: float, margin: float,
                   sigma_m: float) -> float:
    """按模式返回释放阈值 T（释放判据：估计范数 ‖δ̂‖ ≤ T）。"""
    R = r_eff - margin
    if mode == 'exact':
        return T_exact(eps, R, sigma_m)
    if mode == 'chernoff':
        return max(0.0, R - k_chernoff(eps) * sigma_m)
    # 'heuristic'：旧行为 k=1
    return max(0.0, R - 1.0 * sigma_m)


# ==============================================================================
# 论文 §3.1：下洗流均值-方差解耦表与两层 σ_m 物理合成
# ==============================================================================

@dataclass
class AeroCalibrationTable:
    """450 级上机下洗流气动偏移标定表（支持动捕实测覆盖）。

    - `mean_coeff_by_mass`: 质量(kg) → 巡航方向逆风/尾流吹偏系数 c_μ (s)，
      使得确定性均值偏移 μ_aero(m_hat, v_A) ≈ -c_μ(m_hat) * v_A_xy + static_bias_xy；
      （前飞时上机倾斜尾流向后下方吹，轻载受阻略向后漂移）。
    - `sigma_by_mass`: 质量(kg) → 剔除均值后的零均值气动随机散布标准差 σ_aero (m)。
    - `track_by_mass`: 质量(kg) → 下洗流剪切下 B 机跟飞水平标准差 σ_track (m)。
    """
    mean_coeff_by_mass: Dict[float, float] = field(default_factory=lambda: {
        0.10: 0.045,
        0.20: 0.028,
        0.30: 0.020,
        0.40: 0.015,
        0.50: 0.012,
    })
    sigma_by_mass: Dict[float, float] = field(default_factory=lambda: {
        0.10: 0.032,
        0.20: 0.022,
        0.30: 0.016,
        0.40: 0.012,
        0.50: 0.010,
    })
    track_by_mass: Dict[float, float] = field(default_factory=lambda: {
        0.10: 0.035,
        0.20: 0.038,
        0.30: 0.040,
        0.40: 0.043,
        0.50: 0.045,
    })
    static_bias_xy: Tuple[float, float] = (0.0, 0.0)

    @staticmethod
    def _interp(table: Dict[float, float], mass_kg: float) -> float:
        ks = sorted(table.keys())
        vs = [float(table[k]) for k in ks]
        return float(np.interp(float(mass_kg), ks, vs))

    def mean_drift_xy(self, mass_kg: float, v_a_xy: Sequence[float]) -> np.ndarray:
        """确定性下洗流均值偏移 μ_aero(m_hat, v_A) (NED XY, m)，用于 C3 意图前馈消偏。"""
        v = np.asarray(v_a_xy, float).reshape(2)
        c_mu = self._interp(self.mean_coeff_by_mass, mass_kg)
        return -c_mu * v + np.asarray(self.static_bias_xy, float).reshape(2)

    def sigma_aero(self, mass_kg: float) -> float:
        """剔除均值后的零均值气动随机标准差 σ_aero(m_hat) (m)。"""
        return max(0.0, self._interp(self.sigma_by_mass, mass_kg))

    def sigma_track(self, mass_kg: float) -> float:
        """下洗流剪切层下 B 机跟飞水平标准差 σ_track(m_hat) (m)。"""
        return max(0.0, self._interp(self.track_by_mass, mass_kg))

    def to_dict(self) -> Dict[str, Any]:
        """导出为标准 JSON/YAML 兼容字典。"""
        return {
            'mean_coeff_by_mass': {f'{float(k):.3f}': float(v) for k, v in sorted(self.mean_coeff_by_mass.items())},
            'sigma_by_mass': {f'{float(k):.3f}': float(v) for k, v in sorted(self.sigma_by_mass.items())},
            'track_by_mass': {f'{float(k):.3f}': float(v) for k, v in sorted(self.track_by_mass.items())},
            'static_bias_xy': [float(self.static_bias_xy[0]), float(self.static_bias_xy[1])],
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> 'AeroCalibrationTable':
        """从字典反序列化标定表（支持顶层直接字段或嵌套在 `aero_calibration` 键下）。"""
        src = data.get('aero_calibration', data) if isinstance(data, Mapping) else {}
        default = cls()

        def _parse_map(raw: Any, fallback: Dict[float, float]) -> Dict[float, float]:
            if not isinstance(raw, Mapping) or not raw:
                return dict(fallback)
            out = {float(k): float(v) for k, v in raw.items()}
            if any((not math.isfinite(k) or not math.isfinite(v)) for k, v in out.items()):
                raise ValueError('AeroCalibrationTable contains non-finite value')
            return out

        bias_raw = src.get('static_bias_xy', default.static_bias_xy)
        if not isinstance(bias_raw, (list, tuple)) or len(bias_raw) != 2:
            raise ValueError('static_bias_xy must be a 2-element sequence')
        bias = (float(bias_raw[0]), float(bias_raw[1]))
        if not (math.isfinite(bias[0]) and math.isfinite(bias[1])):
            raise ValueError('static_bias_xy contains non-finite value')
        return cls(
            mean_coeff_by_mass=_parse_map(src.get('mean_coeff_by_mass'), default.mean_coeff_by_mass),
            sigma_by_mass=_parse_map(src.get('sigma_by_mass'), default.sigma_by_mass),
            track_by_mass=_parse_map(src.get('track_by_mass'), default.track_by_mass),
            static_bias_xy=bias,
        )

    @classmethod
    def from_file(cls, path: Union[str, Path]) -> 'AeroCalibrationTable':
        """从 JSON 或 YAML 文件加载下洗流标定表（无 ROS 依赖）。"""
        p = Path(path)
        text = p.read_text(encoding='utf-8')
        suffix = p.suffix.lower()
        if suffix in ('.yaml', '.yml'):
            try:
                import yaml  # type: ignore[import-untyped]
            except ImportError as exc:
                raise RuntimeError('加载 YAML 标定表需要安装 PyYAML，或改用 .json 文件') from exc
            loaded = yaml.safe_load(text) or {}
        else:
            loaded = json.loads(text)
        if not isinstance(loaded, Mapping):
            raise ValueError(f'标定文件根对象必须为映射类型: {p}')
        return cls.from_dict(loaded)

    def save(self, path: Union[str, Path], extra_metadata: Mapping[str, Any] | None = None) -> None:
        """保存标定表到 JSON 或 YAML 文件。"""
        p = Path(path)
        p.parent.mkdir(parents=True, exist_ok=True)
        payload: Dict[str, Any] = self.to_dict()
        if extra_metadata:
            payload['metadata'] = dict(extra_metadata)
        suffix = p.suffix.lower()
        if suffix in ('.yaml', '.yml'):
            try:
                import yaml  # type: ignore[import-untyped]
            except ImportError as exc:
                raise RuntimeError('导出 YAML 标定表需要安装 PyYAML，或改用 .json 文件') from exc
            p.write_text(yaml.safe_dump(payload, sort_keys=False, allow_unicode=True), encoding='utf-8')
        else:
            p.write_text(json.dumps(payload, indent=2, ensure_ascii=False) + '\n', encoding='utf-8')


def composite_sigma(
    sigma_rel_eff: float,
    sigma_track: float,
    v_a: float = 0.0,
    sigma_tau_servo: float = 0.02,
    sigma_aero: float = 0.0,
    use_abs_sigma: bool = False,
    sigma_abs: float = 0.212,
) -> float:
    """两层物理合成水平脱靶标准差 σ_m(m_hat, v_A)（docs/PAPER_SPEC.md §3.1）。

    - `use_abs_sigma=True` 用于实验二消融④（复现误用绝对 σ_abs 导致 T=0 证书不可行）。
    """
    s_rel = float(sigma_abs) if use_abs_sigma else max(0.0, float(sigma_rel_eff))
    s_trk = max(0.0, float(sigma_track))
    s_srv = abs(float(v_a)) * max(0.0, float(sigma_tau_servo))
    s_aer = max(0.0, float(sigma_aero))
    return math.sqrt(s_rel * s_rel + s_trk * s_trk + s_srv * s_srv + s_aer * s_aer)


def cert_threshold_physical(
    eps: float,
    r_eff: float,
    margin: float,
    mass_kg: float,
    v_a: float = 0.0,
    sigma_rel_eff: float = 0.002,
    sigma_tau_servo: float = 0.02,
    aero_table: AeroCalibrationTable | None = None,
    mode: str = 'exact',
    use_abs_sigma: bool = False,
    sigma_abs: float = 0.212,
) -> Tuple[float, float]:
    """返回 `(T, sigma_m)`：按物理两层 σ_m 求解精确 Rice 释放阈值。"""
    tbl = aero_table or AeroCalibrationTable()
    s_m = composite_sigma(
        sigma_rel_eff=sigma_rel_eff,
        sigma_track=tbl.sigma_track(mass_kg),
        v_a=v_a,
        sigma_tau_servo=sigma_tau_servo,
        sigma_aero=tbl.sigma_aero(mass_kg),
        use_abs_sigma=use_abs_sigma,
        sigma_abs=sigma_abs,
    )
    T = cert_threshold(mode, eps, r_eff, margin, s_m)
    return T, s_m


def _selftest() -> bool:
    tbl = AeroCalibrationTable()
    T100, sm100 = cert_threshold_physical(0.05, 0.25, 0.05, mass_kg=0.10, v_a=1.0, aero_table=tbl)
    T300, sm300 = cert_threshold_physical(0.05, 0.25, 0.05, mass_kg=0.30, v_a=1.0, aero_table=tbl)
    T_abs, sm_abs = cert_threshold_physical(
        0.05, 0.25, 0.05, mass_kg=0.20, v_a=1.0, aero_table=tbl, use_abs_sigma=True, sigma_abs=0.212
    )
    assert T100 > 0.05 and T300 > T100 * 0.9, f'T100={T100}, T300={T300}'
    assert T_abs == 0.0 and sm_abs >= 0.212, f'T_abs={T_abs}, sm_abs={sm_abs}'
    mu = tbl.mean_drift_xy(0.10, [1.0, 0.0])
    assert mu[0] < 0.0, f'expected backward drift, got {mu}'
    print(f'coord_cert 自测通过 (T100={T100:.3f}m, T300={T300:.3f}m, T_abs={T_abs:.3f}m)')
    return True


if __name__ == '__main__':
    raise SystemExit(0 if _selftest() else 1)
