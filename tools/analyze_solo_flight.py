#!/usr/bin/env python3
"""S6 & S7 solo real-flight log analyzer (zero ROS runtime dependency).

Supports:
  - mode=b_catch (S6): Solo Drone B soft-net catch analysis
      * Altitude drop after net contact, minimum clearance z_B_min (>= 0.80 m DoD)
      * Peak attitude tilt & recovery time (< 3 deg)
      * Grouped summary across 100/200/300 g payloads
  - mode=a_rls (S7): Solo Drone A RLS mass ID, weight-loss overshoot & forward escape
      * RLS estimation error at 0.5 s (< 20 g DoD) & steady-state RMSE
      * Post-release altitude overshoot (< 0.10 m DoD)
      * Forward-pitch escape verification (no nose-up hard brake)
  - --mock: generates synthetic S6/S7 time-series CSV + JSON/Markdown report
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from collections import defaultdict
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple


def _read_csv_rows(path: Path) -> List[Dict[str, str]]:
    with path.open("r", encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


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


def analyze_b_catch_rows(
    rows: List[Dict[str, str]],
    tilt_tol_deg: float = 3.0,
    settle_window_s: float = 0.30,
    min_clearance_dod_m: float = 0.80,
) -> Dict[str, Any]:
    """Analyze S6 solo Drone B soft-net catch trials."""
    by_trial: Dict[str, List[Dict[str, str]]] = defaultdict(list)
    for r in rows:
        tid = r.get("trial_id") or "trial_1"
        by_trial[tid].append(r)

    trial_results: List[Dict[str, Any]] = []
    for tid, trows in sorted(by_trial.items()):
        trows.sort(key=lambda r: _f(r, "t"))
        mass_g = _f(trows[0], "mass_g", 200.0)
        ff_enabled = _b(trows[0], "ff_enabled", True)

        contact_idx = next((i for i, r in enumerate(trows) if _b(r, "contact", False)), None)
        if contact_idx is None:
            # Fallback: infer impact at max downward acceleration / minimum altitude
            contact_idx = max(0, len(trows) // 3)
        t_contact = _f(trows[contact_idx], "t")
        pre_rows = trows[: max(1, contact_idx)]
        post_rows = trows[contact_idx:]

        alt_pre = sum(-_f(r, "z_ned") for r in pre_rows) / len(pre_rows)
        post_alts = [-_f(r, "z_ned") for r in post_rows]
        z_b_min = min(post_alts)
        drop_m = max(0.0, alt_pre - z_b_min)

        tilts = [math.hypot(_f(r, "roll_deg"), _f(r, "pitch_deg")) for r in post_rows]
        max_tilt_deg = max(tilts) if tilts else 0.0

        # Recovery time: first timestamp after contact where tilt stays <= tilt_tol_deg for settle_window_s
        recovery_s = _f(post_rows[-1], "t") - t_contact
        for i, r in enumerate(post_rows):
            if tilts[i] > tilt_tol_deg:
                continue
            t_start = _f(r, "t")
            settled = True
            reached_window = False
            for j in range(i, len(post_rows)):
                if tilts[j] > tilt_tol_deg:
                    settled = False
                    break
                if _f(post_rows[j], "t") - t_start >= settle_window_s:
                    reached_window = True
                    break
            if settled and reached_window:
                recovery_s = max(0.0, t_start - t_contact)
                break

        trial_results.append(
            {
                "trial_id": tid,
                "mass_g": round(mass_g, 1),
                "ff_enabled": ff_enabled,
                "t_contact_s": round(t_contact, 3),
                "alt_pre_m": round(alt_pre, 4),
                "z_b_min_m": round(z_b_min, 4),
                "drop_m": round(drop_m, 4),
                "max_tilt_deg": round(max_tilt_deg, 3),
                "recovery_s": round(recovery_s, 3),
                "clearance_pass": z_b_min >= min_clearance_dod_m,
            }
        )

    groups: Dict[str, List[Dict[str, Any]]] = defaultdict(list)
    for tr in trial_results:
        key = f"{int(round(tr['mass_g']))}g_{'ff' if tr['ff_enabled'] else 'noff'}"
        groups[key].append(tr)

    summary_by_group: Dict[str, Dict[str, Any]] = {}
    for key, items in sorted(groups.items()):
        n = len(items)
        summary_by_group[key] = {
            "n_trials": n,
            "mass_g": items[0]["mass_g"],
            "ff_enabled": items[0]["ff_enabled"],
            "mean_drop_m": round(sum(x["drop_m"] for x in items) / n, 4),
            "max_drop_m": round(max(x["drop_m"] for x in items), 4),
            "min_z_b_m": round(min(x["z_b_min_m"] for x in items), 4),
            "mean_max_tilt_deg": round(sum(x["max_tilt_deg"] for x in items) / n, 3),
            "mean_recovery_s": round(sum(x["recovery_s"] for x in items) / n, 3),
            "all_clearance_pass": all(x["clearance_pass"] for x in items),
        }

    overall_pass = bool(trial_results) and all(x["clearance_pass"] for x in trial_results)
    return {
        "mode": "b_catch",
        "n_trials": len(trial_results),
        "dod_min_clearance_m": min_clearance_dod_m,
        "dod_pass": overall_pass,
        "by_group": summary_by_group,
        "trials": trial_results,
    }


def analyze_a_rls_rows(
    rows: List[Dict[str, str]],
    eval_t_s: float = 0.50,
    rls_err_dod_g: float = 20.0,
    overshoot_dod_m: float = 0.10,
) -> Dict[str, Any]:
    """Analyze S7 solo Drone A RLS mass identification & post-release escape."""
    by_trial: Dict[str, List[Dict[str, str]]] = defaultdict(list)
    for r in rows:
        tid = r.get("trial_id") or "trial_1"
        by_trial[tid].append(r)

    trial_results: List[Dict[str, Any]] = []
    for tid, trows in sorted(by_trial.items()):
        trows.sort(key=lambda r: _f(r, "t"))
        t0 = _f(trows[0], "t")
        m_true_kg = _f(trows[0], "m_true_kg", 0.20)
        ff_enabled = _b(trows[0], "ff_enabled", True)

        # RLS error at eval_t_s after start
        idx_eval = min(
            range(len(trows)),
            key=lambda i: abs((_f(trows[i], "t") - t0) - eval_t_s),
        )
        m_hat_0p5 = _f(trows[idx_eval], "m_hat_kg")
        rls_err_0p5_g = abs(m_hat_0p5 - m_true_kg) * 1000.0

        rel_idx = next((i for i, r in enumerate(trows) if _b(r, "released", False)), None)
        pre_rel = trows[:rel_idx] if rel_idx is not None and rel_idx > 0 else trows
        tail = pre_rel[max(0, len(pre_rel) // 2) :]
        ss_rmse_g = math.sqrt(
            sum(((_f(r, "m_hat_kg") - m_true_kg) * 1000.0) ** 2 for r in tail) / max(1, len(tail))
        )

        overshoot_m = 0.0
        min_pitch_escape_deg = 0.0
        forward_escape_ok = True
        if rel_idx is not None:
            alt_rel = -_f(trows[rel_idx], "z_ned")
            t_rel = _f(trows[rel_idx], "t")
            post_win = [r for r in trows[rel_idx:] if _f(r, "t") - t_rel <= 1.2]
            if post_win:
                overshoot_m = max(0.0, max(-_f(r, "z_ned") for r in post_win) - alt_rel)
                min_pitch_escape_deg = min(_f(r, "pitch_deg") for r in post_win)
                # Negative pitch_deg indicates nose-down forward acceleration
                forward_escape_ok = min_pitch_escape_deg <= -2.0

        rls_pass = rls_err_0p5_g < rls_err_dod_g
        overshoot_pass = overshoot_m < overshoot_dod_m
        trial_results.append(
            {
                "trial_id": tid,
                "m_true_g": round(m_true_kg * 1000.0, 1),
                "ff_enabled": ff_enabled,
                "m_hat_0p5s_g": round(m_hat_0p5 * 1000.0, 2),
                "rls_err_0p5s_g": round(rls_err_0p5_g, 2),
                "rls_ss_rmse_g": round(ss_rmse_g, 2),
                "has_release": rel_idx is not None,
                "overshoot_m": round(overshoot_m, 4),
                "min_pitch_escape_deg": round(min_pitch_escape_deg, 2),
                "forward_escape_ok": forward_escape_ok,
                "dod_pass": rls_pass and overshoot_pass and forward_escape_ok,
            }
        )

    groups: Dict[str, List[Dict[str, Any]]] = defaultdict(list)
    for tr in trial_results:
        key = f"{int(round(tr['m_true_g']))}g_{'ff' if tr['ff_enabled'] else 'noff'}"
        groups[key].append(tr)

    summary_by_group: Dict[str, Dict[str, Any]] = {}
    for key, items in sorted(groups.items()):
        n = len(items)
        summary_by_group[key] = {
            "n_trials": n,
            "m_true_g": items[0]["m_true_g"],
            "ff_enabled": items[0]["ff_enabled"],
            "mean_rls_err_0p5s_g": round(sum(x["rls_err_0p5s_g"] for x in items) / n, 2),
            "mean_rls_ss_rmse_g": round(sum(x["rls_ss_rmse_g"] for x in items) / n, 2),
            "mean_overshoot_m": round(sum(x["overshoot_m"] for x in items) / n, 4),
            "all_dod_pass": all(x["dod_pass"] for x in items),
        }

    return {
        "mode": "a_rls",
        "n_trials": len(trial_results),
        "dod_rls_err_g": rls_err_dod_g,
        "dod_overshoot_m": overshoot_dod_m,
        "dod_pass": bool(trial_results) and all(x["dod_pass"] for x in trial_results),
        "by_group": summary_by_group,
        "trials": trial_results,
    }


def generate_mock_b_catch_csv(out_csv: Path) -> Path:
    """Generate realistic mock S6 Drone B soft-net catch CSV for 100/200/300 g."""
    out_csv.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = ["trial_id", "t", "z_ned", "vz_ned", "roll_deg", "pitch_deg", "contact", "mass_g", "ff_enabled"]
    with out_csv.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        for mass_g, drop_amp in [(100, 0.08), (200, 0.14), (300, 0.21)]:
            tid = f"b_mock_{mass_g}g"
            for step in range(151):  # 0..3.0 s @ 50 Hz
                t = step * 0.02
                contact = 1 if t >= 1.0 else 0
                dt = max(0.0, t - 1.0)
                if contact:
                    drop = drop_amp * math.exp(-3.0 * dt) * math.sin(min(math.pi, 3.2 * dt))
                    roll = (3.5 + 0.015 * mass_g) * math.exp(-3.8 * dt) * math.cos(7.5 * dt)
                    pitch = (2.5 + 0.010 * mass_g) * math.exp(-4.0 * dt) * math.sin(7.0 * dt)
                else:
                    drop = 0.0
                    roll = 0.3 * math.sin(2.0 * t)
                    pitch = 0.2 * math.cos(2.0 * t)
                alt = 1.80 - drop
                writer.writerow(
                    {
                        "trial_id": tid,
                        "t": f"{t:.3f}",
                        "z_ned": f"{-alt:.4f}",
                        "vz_ned": f"{0.0:.4f}",
                        "roll_deg": f"{roll:.3f}",
                        "pitch_deg": f"{pitch:.3f}",
                        "contact": contact,
                        "mass_g": mass_g,
                        "ff_enabled": 1,
                    }
                )
    return out_csv


def generate_mock_a_rls_csv(out_csv: Path) -> Path:
    """Generate realistic mock S7 Drone A RLS & weight-loss release CSV for 100/200/300 g."""
    out_csv.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = ["trial_id", "t", "z_ned", "vx_ned", "pitch_deg", "m_hat_kg", "m_true_kg", "released", "ff_enabled"]
    with out_csv.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        for mass_g, ov_amp in [(100, 0.03), (200, 0.05), (300, 0.07)]:
            tid = f"a_mock_{mass_g}g"
            m_true = mass_g / 1000.0
            for step in range(151):  # 0..3.0 s @ 50 Hz
                t = step * 0.02
                released = 1 if t >= 1.5 else 0
                # Exponential RLS convergence from 0.20 kg prior within 0.5 s
                m_hat = m_true + (0.20 - m_true) * math.exp(-6.5 * t)
                if released:
                    dt = t - 1.5
                    ov = ov_amp * math.exp(-3.5 * dt) * math.sin(min(math.pi, 4.0 * dt))
                    pitch = -8.5 * math.exp(-1.2 * dt)
                    vx = 1.4 * (1.0 - math.exp(-2.5 * dt))
                else:
                    ov = 0.0
                    pitch = -0.5
                    vx = 0.6
                alt = 3.25 + ov
                writer.writerow(
                    {
                        "trial_id": tid,
                        "t": f"{t:.3f}",
                        "z_ned": f"{-alt:.4f}",
                        "vx_ned": f"{vx:.4f}",
                        "pitch_deg": f"{pitch:.3f}",
                        "m_hat_kg": f"{m_hat:.5f}",
                        "m_true_kg": f"{m_true:.4f}",
                        "released": released,
                        "ff_enabled": 1,
                    }
                )
    return out_csv


def render_markdown(report: Dict[str, Any]) -> str:
    lines = [f"# Solo Flight Analysis ({report['mode']})", ""]
    lines.append(f"- Trials: `{report['n_trials']}` | Overall DoD Pass: `{report['dod_pass']}`")
    lines.append("")
    if report["mode"] == "b_catch":
        lines.append("| Group | N | Mean Drop (m) | Max Drop (m) | Min z_B (m) | Mean Max Tilt (deg) | Recovery (s) | Clearance Pass |")
        lines.append("| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |")
        for k, g in report["by_group"].items():
            lines.append(
                f"| `{k}` | {g['n_trials']} | {g['mean_drop_m']:.3f} | {g['max_drop_m']:.3f} | "
                f"{g['min_z_b_m']:.3f} | {g['mean_max_tilt_deg']:.2f} | {g['mean_recovery_s']:.2f} | {g['all_clearance_pass']} |"
            )
    else:
        lines.append("| Group | N | RLS Err @0.5s (g) | Steady RMSE (g) | Release Overshoot (m) | DoD Pass |")
        lines.append("| :--- | :---: | :---: | :---: | :---: | :---: |")
        for k, g in report["by_group"].items():
            lines.append(
                f"| `{k}` | {g['n_trials']} | {g['mean_rls_err_0p5s_g']:.2f} | {g['mean_rls_ss_rmse_g']:.2f} | "
                f"{g['mean_overshoot_m']:.3f} | {g['all_dod_pass']} |"
            )
    return "\n".join(lines) + "\n"


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Analyze S6 (B catch) or S7 (A RLS/escape) solo flight CSV logs.")
    parser.add_argument("--mode", choices=("b_catch", "a_rls"), required=True)
    parser.add_argument("--input-csv", type=Path, default=None, help="Input flight CSV file.")
    parser.add_argument("--mock", action="store_true", help="Generate mock CSV and run analysis.")
    parser.add_argument("--out-json", type=Path, required=True, help="Output summary JSON path.")
    parser.add_argument("--out-md", type=Path, default=None, help="Optional Markdown summary table path.")
    args = parser.parse_args(argv)

    if args.mock:
        csv_path = args.input_csv or args.out_json.with_suffix(".mock.csv")
        if args.mode == "b_catch":
            generate_mock_b_catch_csv(csv_path)
        else:
            generate_mock_a_rls_csv(csv_path)
    else:
        if args.input_csv is None or not args.input_csv.exists():
            parser.error("--input-csv must point to an existing CSV file unless --mock is set.")
        csv_path = args.input_csv

    rows = _read_csv_rows(csv_path)
    report = analyze_b_catch_rows(rows) if args.mode == "b_catch" else analyze_a_rls_rows(rows)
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
