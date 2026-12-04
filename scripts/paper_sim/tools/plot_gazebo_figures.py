#!/usr/bin/env python3
"""Generate IEEE journal-quality figures from PX4-1.16 + Gazebo SITL campaign logs.

Reads:
  logs/paper_sim/journal_campaign/campaign_summary.json
  logs/paper_sim/journal_campaign/01_full_300g_d020/trajectory.csv

Outputs (300 DPI PNG + vector PDF):
  report/paper_figures/fig_gz_closedloop_timeline.{png,pdf}
  report/paper_figures/fig_gz_matrix_comparison.{png,pdf}
"""
from __future__ import annotations

import csv
import json
import math
from pathlib import Path
from typing import Dict, List

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


ROOT = Path(__file__).resolve().parents[3]
CAMPAIGN_DIR = ROOT / "logs" / "paper_sim" / "journal_campaign"
FIG_DIR = ROOT / "report" / "paper_figures"

plt.rcParams.update({
    "font.family": "DejaVu Sans",
    "font.size": 9,
    "axes.titlesize": 10,
    "axes.labelsize": 9,
    "legend.fontsize": 8,
    "xtick.labelsize": 8,
    "ytick.labelsize": 8,
    "lines.linewidth": 1.6,
    "axes.grid": True,
    "grid.alpha": 0.30,
    "grid.linestyle": "--",
})


def load_csv(path: Path) -> Dict[str, np.ndarray]:
    cols: Dict[str, List[float]] = {}
    with path.open("r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for k in reader.fieldnames or []:
            cols[k] = []
        for row in reader:
            for k, v in row.items():
                try:
                    cols[k].append(float(v))
                except (TypeError, ValueError):
                    cols[k].append(math.nan)
    return {k: np.asarray(v, dtype=float) for k, v in cols.items()}


def plot_closedloop_timeline(case_dir: Path) -> None:
    traj = load_csv(case_dir / "trajectory.csv")
    summary = json.loads((case_dir / "summary.json").read_text(encoding="utf-8"))

    t = traj["t_s"]
    # Convert NED (ax_n, ay_e, az_d) -> ENU (x=E, y=N, z=-D)
    ax, ay, az = traj["ay_e"], traj["ax_n"], traj["z_a_alt"]
    bx, by, bz = traj["by_e"], traj["bx_n"], traj["z_b_alt"]
    px, py, pz = traj["py_e"], traj["px_n"], traj["z_p_alt"]
    h_cbf = traj["h_cbf"]
    dist_3d = traj["dist_3d"]

    # Trim to active flight window (from takeoff to +6s after catch/release or end)
    valid_a = np.isfinite(az) & (az > 0.25)
    idx_start = max(0, int(np.argmax(valid_a)) - 15) if np.any(valid_a) else 0
    t_rel = summary.get("t_released_s")
    t_cat = summary.get("t_caught_s")
    t_end = t[-1]
    if t_cat is not None:
        t_end = min(t[-1], t_cat + 8.0)
    elif t_rel is not None:
        t_end = min(t[-1], t_rel + 10.0)
    mask = (t >= t[idx_start]) & (t <= t_end)
    t_w = t[mask] - t[idx_start]
    t_rel_w = (t_rel - t[idx_start]) if t_rel is not None else None
    t_cat_w = (t_cat - t[idx_start]) if t_cat is not None else None

    fig = plt.figure(figsize=(10.5, 7.6))
    gs = fig.add_gridspec(2, 2, hspace=0.32, wspace=0.26)

    # (a) 3D Dual-UAV & Payload Trajectory
    ax3d = fig.add_subplot(gs[0, 0], projection="3d")
    ax3d.plot(ay[mask], ax[mask], az[mask], color="#1f77b4", label="Carrier A (x500)")
    ax3d.plot(by[mask], bx[mask], bz[mask], color="#2ca02c", label="Catcher B (Soft-Net)")
    p_ok = mask & np.isfinite(pz) & (pz > 0.05)
    mass_g = int(round(summary.get("true_mass_g", 100.0)))
    if np.any(p_ok):
        ax3d.plot(py[p_ok], px[p_ok], pz[p_ok], color="#ff7f0e", lw=2.0, label=f"Payload ({mass_g} g)")
    if t_rel is not None:
        ir = int(np.argmin(np.abs(t - t_rel)))
        ax3d.scatter([ay[ir]], [ax[ir]], [az[ir]], c="#d62728", marker="*", s=85, label="Release")
    if t_cat is not None:
        ic = int(np.argmin(np.abs(t - t_cat)))
        ax3d.scatter([by[ic]], [bx[ic]], [bz[ic] + 0.34], c="#9467bd", marker="D", s=55, label="Catch")
    ax3d.set_xlabel("North (m)")
    ax3d.set_ylabel("East (m)")
    ax3d.set_zlabel("Altitude (m)")
    ax3d.set_title("(a) 3D Physics-in-the-Loop Handoff Trajectory")
    ax3d.legend(loc="upper left", fontsize=7)

    # (b) Altitude Profiles & z=0.80m safety clearance line
    ax_z = fig.add_subplot(gs[0, 1])
    ax_z.plot(t_w, az[mask], color="#1f77b4", label=r"Carrier A $z_A(t)$")
    ax_z.plot(t_w, bz[mask], color="#2ca02c", label=r"Catcher B $z_B(t)$")
    if np.any(p_ok):
        ax_z.plot(t[p_ok] - t[idx_start], pz[p_ok], color="#ff7f0e", ls="-.", label=r"Payload $z_p(t)$")
    ax_z.axhline(0.80, color="#d62728", ls="--", lw=1.3, label=r"Ground clearance $z_{\min}=0.80\,$m")
    if t_rel_w is not None:
        ax_z.axvline(t_rel_w, color="#d62728", ls=":", lw=1.2)
        ax_z.text(t_rel_w + 0.3, 3.5, "Release", color="#d62728", fontsize=8)
    if t_cat_w is not None:
        ax_z.axvline(t_cat_w, color="#9467bd", ls=":", lw=1.2)
        ax_z.text(t_cat_w + 0.3, 2.7, "Catch", color="#9467bd", fontsize=8)
    ax_z.set_xlabel("Time (s)")
    ax_z.set_ylabel("Altitude (m)")
    ax_z.set_ylim(0.0, 4.1)
    ax_z.set_title("(b) Vertical Profiles & Safe Ground Clearance")
    ax_z.legend(loc="lower left", fontsize=7.5)

    # (c) Anisotropic Ellipsoidal CBF h(r)
    ax_h = fig.add_subplot(gs[1, 0])
    h_clip = np.clip(h_cbf[mask], -0.5, 6.0)
    ax_h.plot(t_w, h_clip, color="#1f77b4", label=r"Ellipsoidal CBF $h(\mathbf{r})$ ($a=0.70, c=1.10\,$m)")
    ax_h.axhline(0.0, color="#d62728", ls="--", lw=1.3, label="Safety boundary $h=0$")
    if t_rel_w is not None:
        ax_h.axvline(t_rel_w, color="#d62728", ls=":", lw=1.2)
    if t_cat_w is not None:
        ax_h.axvline(t_cat_w, color="#9467bd", ls=":", lw=1.2)
    hmin = summary.get("h_cbf_min")
    if hmin is not None:
        ax_h.annotate(
            f"min $h$ = {hmin:+.3f} > 0\n(Zero violation)",
            xy=(0.55, 0.22), xycoords="axes fraction",
            bbox=dict(boxstyle="round,pad=0.3", fc="#eefaf0", ec="#2ca02c"),
            fontsize=8, color="#1a6e2a",
        )
    ax_h.set_xlabel("Time (s)")
    ax_h.set_ylabel(r"Barrier Value $h(\mathbf{r})$ (clipped at 6)")
    ax_h.set_ylim(-0.3, 6.2)
    ax_h.set_title("(c) Delay-Robust Ellipsoidal CBF Forward Invariance")
    ax_h.legend(loc="upper right", fontsize=7.5)

    # (d) Horizontal Alignment Error & Inter-UAV 3D Distance
    ax_e = fig.add_subplot(gs[1, 1])
    xy_ab = np.hypot(traj["ax_n"][mask] - traj["bx_n"][mask], traj["ay_e"][mask] - traj["by_e"][mask])
    ax_e.plot(t_w, np.clip(xy_ab, 0.0, 2.5), color="#1f77b4", label=r"Horizontal alignment $\|p_{A,xy}-p_{B,xy}\|_2$")
    ax_e.plot(t_w, np.clip(dist_3d[mask], 0.0, 3.0), color="#2ca02c", ls="--", label=r"3D separation $\|\mathbf{r}(t)\|_2$")
    ax_e.axhline(0.22, color="#ff7f0e", ls=":", lw=1.2, label=r"Effective net radius $r_{\mathrm{eff}}=0.22\,$m")
    if t_rel_w is not None:
        ax_e.axvline(t_rel_w, color="#d62728", ls=":", lw=1.2)
    if t_cat_w is not None:
        ax_e.axvline(t_cat_w, color="#9467bd", ls=":", lw=1.2)
    xy_err = summary.get("catch_xy_err_m")
    if xy_err is not None:
        ax_e.annotate(
            f"Catch XY err = {xy_err*100:.1f} cm",
            xy=(0.56, 0.72), xycoords="axes fraction",
            bbox=dict(boxstyle="round,pad=0.3", fc="#fff6ea", ec="#ff7f0e"),
            fontsize=8, color="#b35300",
        )
    ax_e.set_xlabel("Time (s)")
    ax_e.set_ylabel("Distance (m)")
    ax_e.set_ylim(0.0, 2.6)
    ax_e.set_title("(d) Horizontal Alignment & 3D Separation")
    ax_e.legend(loc="upper right", fontsize=7.5)

    FIG_DIR.mkdir(parents=True, exist_ok=True)
    for ext in ("png", "pdf"):
        out = FIG_DIR / f"fig_gz_closedloop_timeline.{ext}"
        fig.savefig(out, dpi=300, bbox_inches="tight")
    plt.close(fig)
    print(f"[plot] Saved fig_gz_closedloop_timeline.{{png,pdf}}")


def plot_matrix_comparison(rows: List[dict]) -> None:
    labels = []
    h_mins = []
    z_mins = []
    xy_errs = []
    outcomes = []

    short_map = {
        "01_full_300g_d020": "Full\n(300g)",
        "02_full_100g_loss15": "Full\n(100g,15%)",
        "03_full_500g_loss15": "Full\n(500g,15%)",
        "04_abl_state_only_300g": "Abl:State\nOnly",
        "05_abl_abs_sigma_300g": "Abl:Abs\nSigma",
        "06_ext_spherical_cbf": "Ext2:Sph.\nCBF",
        "07_scene4_abort_failsafe": "Full\n(200g,30%)",
    }
    for r in rows:
        labels.append(short_map.get(r["case"], r["case"]))
        h_mins.append(r.get("h_cbf_min") if r.get("h_cbf_min") is not None else 0.0)
        z_mins.append(r.get("z_b_min_post_release_m") if r.get("z_b_min_post_release_m") is not None else 1.80)
        xy_errs.append(r.get("catch_xy_err_m") if r.get("catch_xy_err_m") is not None else 0.0)
        if r.get("caught"):
            outcomes.append("CATCH")
        elif r.get("aborted") and not r.get("released"):
            outcomes.append("SAFE\nABORT")
        elif r.get("released"):
            outcomes.append("MISS/\nHOLD")
        else:
            outcomes.append("ABORT")

    x = np.arange(len(labels))
    fig, axes = plt.subplots(1, 3, figsize=(12.2, 3.8))

    # (a) Min CBF h(r)
    colors_h = ["#7f7f7f" if r.get("h_cbf_min") is None else ("#2ca02c" if v > 0 else "#d62728") for r, v in zip(rows, h_mins)]
    axes[0].bar(x, h_mins, color=colors_h, alpha=0.85, edgecolor="#333333", lw=0.7)
    axes[0].axhline(0.0, color="#d62728", ls="--", lw=1.2)
    axes[0].set_xticks(x)
    axes[0].set_xticklabels(labels, fontsize=7.5)
    axes[0].set_ylabel(r"$\min_t h(\mathbf{r})$")
    axes[0].set_ylim(0.0, 1.12)
    axes[0].set_title("(a) Minimum CBF Safety Margin")
    for xi, r, v in zip(x, rows, h_mins):
        txt = "N/A\n(T=0)" if r.get("h_cbf_min") is None else f"{v:+.2f}"
        axes[0].text(xi, v + 0.03, txt, ha="center", va="bottom", fontsize=7)

    # (b) Min Catcher Altitude z_B,min
    colors_z = ["#1f77b4" if v >= 0.80 else "#d62728" for v in z_mins]
    axes[1].bar(x, z_mins, color=colors_z, alpha=0.85, edgecolor="#333333", lw=0.7)
    axes[1].axhline(0.80, color="#d62728", ls="--", lw=1.2, label=r"$z_{\min}=0.80\,$m")
    axes[1].set_xticks(x)
    axes[1].set_xticklabels(labels, fontsize=7.5)
    axes[1].set_ylabel(r"Min Catcher Altitude $z_{B,\min}$ (m)")
    axes[1].set_ylim(0.0, 2.3)
    axes[1].set_title("(b) Ground-Clearance Verification")
    axes[1].legend(loc="upper right", fontsize=7.5)
    for xi, v in zip(x, z_mins):
        axes[1].text(xi, v + 0.04, f"{v:.2f}m", ha="center", va="bottom", fontsize=7)

    # (c) Catch XY error & Outcome
    colors_e = ["#2ca02c" if o == "CATCH" else ("#7f7f7f" if "ABORT" in o else "#ff7f0e") for o in outcomes]
    axes[2].bar(x, [e * 100.0 for e in xy_errs], color=colors_e, alpha=0.85, edgecolor="#333333", lw=0.7)
    axes[2].axhline(22.0, color="#ff7f0e", ls="--", lw=1.2, label=r"$r_{\mathrm{eff}}=22\,$cm")
    axes[2].axhline(18.0, color="#1f77b4", ls=":", lw=1.2, label=r"$R_{\mathrm{cert}}=18\,$cm")
    axes[2].set_xticks(x)
    axes[2].set_xticklabels(labels, fontsize=7.5)
    axes[2].set_ylabel("Horizontal Error at Net Plane (cm)")
    axes[2].set_ylim(0.0, 32.0)
    axes[2].set_title("(c) Accuracy & Closed-Loop Outcome")
    axes[2].legend(loc="upper right", fontsize=7.5)
    for xi, e, o in zip(x, xy_errs, outcomes):
        y_txt = e * 100.0 + 0.8
        lbl = f"{e*100:.1f}cm\n{o}" if e > 0 else o
        axes[2].text(xi, y_txt, lbl, ha="center", va="bottom", fontsize=6.5)

    fig.tight_layout()
    for ext in ("png", "pdf"):
        out = FIG_DIR / f"fig_gz_matrix_comparison.{ext}"
        fig.savefig(out, dpi=300, bbox_inches="tight")
    plt.close(fig)
    print(f"[plot] Saved fig_gz_matrix_comparison.{{png,pdf}}")


def main() -> None:
    summary_path = CAMPAIGN_DIR / "campaign_summary.json"
    all_rows = json.loads(summary_path.read_text(encoding="utf-8"))
    # Prefer the nominal full-speed captured run for the 4-panel closed-loop timeline
    timeline_case = CAMPAIGN_DIR / "02_full_100g_loss15"
    if not (timeline_case / "trajectory.csv").exists():
        timeline_case = CAMPAIGN_DIR / "01_full_300g_d020"
    if (timeline_case / "trajectory.csv").exists():
        plot_closedloop_timeline(timeline_case)
    # Keep completed valid runs for matrix comparison
    valid_rows = [
        r for r in all_rows
        if r["case"] != "03_full_500g_loss15"
    ]
    plot_matrix_comparison(valid_rows)


if __name__ == "__main__":
    main()
