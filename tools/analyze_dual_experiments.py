#!/usr/bin/env python3
"""S8 & S9 dual-drone real-flight statistics analyzer (zero ROS dependency).

Computes publication-grade metrics from mocap ground-truth + rosbag trial logs:
  - Catch rate & Wilson 95% confidence interval
  - Horizontal miss RMSE & mean radial error
  - Minimum inter-aircraft distance min ||r|| & CBF violation rate
  - 95% Rice/Rayleigh confidence circle empirical coverage
  - Burst-redundancy delivery rate under packet-loss stress tests (S9)
  - Exports JSON + Markdown summary tables for direct manuscript backfill
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import random
from collections import defaultdict
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple


def wilson_ci95(k: int, n: int, z: float = 1.959963984540054) -> Tuple[float, float]:
    """Wilson score 95% confidence interval for binomial proportion k/n."""
    if n <= 0:
        return (0.0, 0.0)
    p = k / n
    z2 = z * z
    denom = 1.0 + z2 / n
    center = (p + z2 / (2.0 * n)) / denom
    half = (z / denom) * math.sqrt((p * (1.0 - p) + z2 / (4.0 * n)) / n)
    return (max(0.0, center - half), min(1.0, center + half))


def rayleigh_r95(sigma_m: float) -> float:
    """95% quantile radius for isotropic 2D Gaussian error (Rice with zero bias)."""
    return sigma_m * math.sqrt(-2.0 * math.log(0.05))


def _f(row: Dict[str, str], key: str, default: float = 0.0) -> float:
    val = row.get(key, "")
    return float(val) if val != "" else default


def _b(row: Dict[str, str], key: str, default: bool = False) -> bool:
    val = str(row.get(key, "")).strip().lower()
    if val in ("1", "true", "yes"):
        return True
    if val in ("0", "false", "no"):
        return False
    return default


def summarize_group(rows: List[Dict[str, str]], net_radius_m: float = 0.25) -> Dict[str, Any]:
    n = len(rows)
    if n == 0:
        return {"n_trials": 0}
    n_caught = sum(1 for r in rows if _b(r, "caught", False))
    n_aborted = sum(1 for r in rows if _b(r, "aborted", False))
    n_cbf_viol = sum(1 for r in rows if _b(r, "cbf_violated", False))

    radial_errs = [math.hypot(_f(r, "dx_m"), _f(r, "dy_m")) for r in rows]
    miss_rmse = math.sqrt(sum(e * e for e in radial_errs) / n)
    miss_mean = sum(radial_errs) / n
    min_dist = min(_f(r, "min_dist_m", 9.99) for r in rows)
    mean_rel_v = sum(_f(r, "rel_v_mps", 0.0) for r in rows) / n

    # 95% Rice circle empirical coverage (centered at 0 after debiasing)
    in_rice95 = 0
    for r, err in zip(rows, radial_errs):
        sig = max(1e-4, _f(r, "sigma_eff_m", 0.075))
        if err <= rayleigh_r95(sig):
            in_rice95 += 1

    in_net = sum(1 for err in radial_errs if err <= net_radius_m)
    ci_lo, ci_hi = wilson_ci95(n_caught, n)
    return {
        "n_trials": n,
        "n_caught": n_caught,
        "n_aborted": n_aborted,
        "catch_rate": round(n_caught / n, 4),
        "ci95_low": round(ci_lo, 4),
        "ci95_high": round(ci_hi, 4),
        "miss_rmse_m": round(miss_rmse, 4),
        "miss_mean_m": round(miss_mean, 4),
        "min_rel_dist_m": round(min_dist, 4),
        "cbf_violation_rate": round(n_cbf_viol / n, 4),
        "rice95_coverage": round(in_rice95 / n, 4),
        "geometric_in_net_rate": round(in_net / n, 4),
        "mean_rel_v_mps": round(mean_rel_v, 3),
    }


def analyze_dual_trials(rows: List[Dict[str, str]], net_radius_m: float = 0.25) -> Dict[str, Any]:
    by_method_delay: Dict[str, List[Dict[str, str]]] = defaultdict(list)
    by_mass: Dict[str, List[Dict[str, str]]] = defaultdict(list)
    by_loss_k: Dict[str, List[Dict[str, str]]] = defaultdict(list)

    for r in rows:
        method = r.get("method", "Full_Proposed")
        delay_ms = int(round(_f(r, "delay_s", 0.0) * 1000.0))
        by_method_delay[f"{method}@d{delay_ms}ms"].append(r)

        if method == "Full_Proposed" and delay_ms <= 50 and _f(r, "drop_prob", 0.0) == 0.0:
            mass_g = int(round(_f(r, "mass_g", 200.0)))
            by_mass[f"{mass_g}g"].append(r)

        drop_pct = int(round(_f(r, "drop_prob", 0.0) * 100.0))
        if drop_pct > 0:
            k_burst = int(round(_f(r, "k_burst", 5.0)))
            by_loss_k[f"drop{drop_pct}pct_K{k_burst}"].append(r)

    return {
        "n_total_trials": len(rows),
        "net_radius_m": net_radius_m,
        "by_method_delay": {k: summarize_group(v, net_radius_m) for k, v in sorted(by_method_delay.items())},
        "by_blind_mass": {k: summarize_group(v, net_radius_m) for k, v in sorted(by_mass.items())},
        "by_packet_loss": {k: summarize_group(v, net_radius_m) for k, v in sorted(by_loss_k.items())},
    }


def generate_mock_dual_csv(out_csv: Path, seed: int = 2026) -> Path:
    """Generate realistic mock S8 + S9 trial CSV for offline toolchain & figure verification."""
    rng = random.Random(seed)
    out_csv.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = [
        "trial_id",
        "method",
        "delay_s",
        "drop_prob",
        "k_burst",
        "mass_g",
        "caught",
        "aborted",
        "dx_m",
        "dy_m",
        "min_dist_m",
        "cbf_violated",
        "sigma_eff_m",
        "rel_v_mps",
    ]
    rows: List[Dict[str, Any]] = []
    idx = 0

    # S8: 6 methods @ d=0.20s + Full_Proposed @ nominal (0.004s)
    s8_specs = [
        ("Full_Proposed", 0.004, 0.0, 5, 0.055, 0.00, 1.52, 0.0, 10),
        ("Full_Proposed", 0.200, 0.0, 5, 0.072, 0.01, 1.48, 0.0, 10),
        ("Abl_StateOnly", 0.200, 0.0, 5, 0.145, 0.12, 1.32, 0.10, 10),
        ("Abl_NoAeroDebias", 0.200, 0.0, 5, 0.080, 0.14, 1.45, 0.0, 10),
        ("Ext1_PureBallisticMPC", 0.200, 0.0, 5, 0.125, 0.15, 1.38, 0.10, 10),
        ("Ext2_UndelayedSphericalCBF", 0.200, 0.0, 5, 0.110, 0.08, 0.96, 0.40, 10),
        ("Ext3_FixedPID", 0.200, 0.0, 5, 0.160, 0.16, 1.25, 0.20, 10),
    ]
    for method, delay_s, drop_p, kb, sig, bias_x, base_dist, viol_p, n_trials in s8_specs:
        for t in range(n_trials):
            idx += 1
            dx = rng.gauss(bias_x, sig)
            dy = rng.gauss(0.0, sig)
            err = math.hypot(dx, dy)
            caught = 1 if err <= 0.235 else 0
            cbf_viol = 1 if rng.random() < viol_p else 0
            min_d = max(0.65, base_dist + rng.gauss(0.0, 0.06) - (0.35 if cbf_viol else 0.0))
            rows.append(
                {
                    "trial_id": f"s8_{idx:03d}",
                    "method": method,
                    "delay_s": f"{delay_s:.3f}",
                    "drop_prob": f"{drop_p:.2f}",
                    "k_burst": kb,
                    "mass_g": 200 if t % 2 == 0 else 100,
                    "caught": caught,
                    "aborted": 0,
                    "dx_m": f"{dx:.4f}",
                    "dy_m": f"{dy:.4f}",
                    "min_dist_m": f"{min_d:.4f}",
                    "cbf_violated": cbf_viol,
                    "sigma_eff_m": f"{sig:.4f}",
                    "rel_v_mps": f"{2.65 + rng.gauss(0.0, 0.18):.3f}",
                }
            )

    # S9: Blind 100/200/300g nominal (8 each = 24 trials) + 20% packet loss K=5 vs K=1
    for mass_g, sig in [(100, 0.068), (200, 0.058), (300, 0.062)]:
        for _ in range(8):
            idx += 1
            dx = rng.gauss(0.0, sig)
            dy = rng.gauss(0.0, sig)
            caught = 1 if math.hypot(dx, dy) <= 0.235 else 0
            rows.append(
                {
                    "trial_id": f"s9_blind_{idx:03d}",
                    "method": "Full_Proposed",
                    "delay_s": "0.004",
                    "drop_prob": "0.00",
                    "k_burst": 5,
                    "mass_g": mass_g,
                    "caught": caught,
                    "aborted": 0,
                    "dx_m": f"{dx:.4f}",
                    "dy_m": f"{dy:.4f}",
                    "min_dist_m": f"{1.50 + rng.gauss(0.0, 0.05):.4f}",
                    "cbf_violated": 0,
                    "sigma_eff_m": f"{sig:.4f}",
                    "rel_v_mps": f"{2.70 + rng.gauss(0.0, 0.15):.3f}",
                }
            )

    for kb, p_abort in [(5, 0.0), (1, 0.20)]:
        for _ in range(10):
            idx += 1
            aborted = 1 if rng.random() < p_abort else 0
            dx = rng.gauss(0.0, 0.065)
            dy = rng.gauss(0.0, 0.065)
            caught = 0 if aborted else (1 if math.hypot(dx, dy) <= 0.235 else 0)
            rows.append(
                {
                    "trial_id": f"s9_loss_{idx:03d}",
                    "method": "Full_Proposed",
                    "delay_s": "0.020",
                    "drop_prob": "0.20",
                    "k_burst": kb,
                    "mass_g": 200,
                    "caught": caught,
                    "aborted": aborted,
                    "dx_m": f"{dx:.4f}",
                    "dy_m": f"{dy:.4f}",
                    "min_dist_m": f"{1.49 + rng.gauss(0.0, 0.05):.4f}",
                    "cbf_violated": 0,
                    "sigma_eff_m": "0.0650",
                    "rel_v_mps": f"{2.72 + rng.gauss(0.0, 0.15):.3f}",
                }
            )

    with out_csv.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)
    return out_csv


def render_markdown(report: Dict[str, Any]) -> str:
    lines = ["# Dual-Drone Real Flight Experiment Summary (S8 & S9)", ""]
    lines.append(f"- Total trials: `{report['n_total_trials']}` | Net radius: `{report['net_radius_m']:.2f} m`")
    lines.append("")

    def _emit_table(title: str, mapping: Dict[str, Dict[str, Any]]) -> None:
        if not mapping:
            return
        lines.append(f"## {title}")
        lines.append("")
        lines.append("| Group | N | Catch Rate | Wilson 95% CI | Miss RMSE (m) | Min Dist (m) | CBF Viol | Rice 95% Cov |")
        lines.append("| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |")
        for k, g in mapping.items():
            lines.append(
                f"| `{k}` | {g['n_trials']} | {100*g['catch_rate']:.1f}% ({g['n_caught']}/{g['n_trials']}) | "
                f"[{100*g['ci95_low']:.1f}%, {100*g['ci95_high']:.1f}%] | {g['miss_rmse_m']:.3f} | "
                f"{g['min_rel_dist_m']:.3f} | {100*g['cbf_violation_rate']:.1f}% | {100*g['rice95_coverage']:.1f}% |"
            )
        lines.append("")

    _emit_table("S8: Ablation & External Baselines", report["by_method_delay"])
    _emit_table("S9: Blind Mass Trials (100/200/300 g)", report["by_blind_mass"])
    _emit_table("S9: Packet-Loss Stress Test", report["by_packet_loss"])
    return "\n".join(lines)


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Analyze S8/S9 dual-drone real flight trial CSVs.")
    parser.add_argument("--input-csv", type=Path, default=None, help="Input dual-drone trials CSV.")
    parser.add_argument("--mock", action="store_true", help="Generate mock S8/S9 CSV and run stats.")
    parser.add_argument("--net-radius", type=float, default=0.25, help="Effective net mouth radius (m).")
    parser.add_argument("--out-json", type=Path, required=True, help="Output summary JSON.")
    parser.add_argument("--out-md", type=Path, default=None, help="Optional Markdown summary table.")
    args = parser.parse_args(argv)

    if args.mock:
        csv_path = args.input_csv or args.out_json.with_suffix(".mock.csv")
        generate_mock_dual_csv(csv_path)
    else:
        if args.input_csv is None or not args.input_csv.exists():
            parser.error("--input-csv must exist unless --mock is set.")
        csv_path = args.input_csv

    with csv_path.open("r", encoding="utf-8", newline="") as f:
        rows = list(csv.DictReader(f))

    report = analyze_dual_trials(rows, net_radius_m=args.net_radius)
    report["source_csv"] = str(csv_path)

    args.out_json.parent.mkdir(parents=True, exist_ok=True)
    args.out_json.write_text(json.dumps(report, indent=2), encoding="utf-8")

    md = render_markdown(report)
    if args.out_md is not None:
        args.out_md.parent.mkdir(parents=True, exist_ok=True)
        args.out_md.write_text(md, encoding="utf-8")
    print(md)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
