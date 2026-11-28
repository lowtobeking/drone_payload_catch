#!/usr/bin/env python3
"""make_system_arch_figure.py —— 生成论文期刊级系统架构与双链路物理隔离总图（Fig. 1）。

输出：
  - report/paper_figures/fig_system_architecture.png (300 dpi 白底高清)
  - report/paper_figures/fig_system_architecture.pdf (出版级矢量 PDF)
"""
from __future__ import annotations

from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Ellipse, FancyArrowPatch, FancyBboxPatch, Polygon

ROOT = Path(__file__).resolve().parents[1]
OUT_DIR = ROOT / 'report' / 'paper_figures'


def _box(
    ax: plt.Axes,
    x: float,
    y: float,
    w: float,
    h: float,
    title: str,
    body: str = '',
    fc: str = '#F4F8FC',
    ec: str = '#0072B2',
    title_color: str = '#0B3954',
    lw: float = 1.25,
    title_fs: float = 7.8,
    body_fs: float = 6.5,
    title_y_ratio: float = 0.72,
    body_y_ratio: float = 0.32,
    radius: float = 0.014,
    zorder: int = 3,
) -> None:
    patch = FancyBboxPatch(
        (x, y), w, h,
        boxstyle=f'round,pad=0.006,rounding_size={radius}',
        facecolor=fc, edgecolor=ec, linewidth=lw, zorder=zorder,
    )
    ax.add_patch(patch)
    if body:
        ax.text(x + w / 2.0, y + h * title_y_ratio, title, ha='center', va='center',
                fontsize=title_fs, fontweight='bold', color=title_color, zorder=zorder + 1)
        ax.text(x + w / 2.0, y + h * body_y_ratio, body, ha='center', va='center',
                fontsize=body_fs, color='#262626', linespacing=1.24, zorder=zorder + 1)
    else:
        ax.text(x + w / 2.0, y + h / 2.0, title, ha='center', va='center',
                fontsize=title_fs, fontweight='bold', color=title_color, linespacing=1.2, zorder=zorder + 1)


def _arrow(
    ax: plt.Axes,
    p0: tuple[float, float],
    p1: tuple[float, float],
    color: str = '#333333',
    lw: float = 1.3,
    ls: str = '-',
    rad: float = 0.0,
    style: str = '-|>',
    ms: float = 9.5,
    zorder: int = 5,
) -> None:
    arr = FancyArrowPatch(
        p0, p1,
        connectionstyle=f'arc3,rad={rad}',
        arrowstyle=style,
        mutation_scale=ms,
        color=color,
        linewidth=lw,
        linestyle=ls,
        zorder=zorder,
    )
    ax.add_patch(arr)


def build_figure() -> tuple[Path, Path]:
    plt.rcParams.update({
        'font.family': 'sans-serif',
        'font.sans-serif': ['DejaVu Sans', 'Arial', 'Helvetica'],
        'mathtext.fontset': 'dejavusans',
        'figure.facecolor': 'white',
        'savefig.facecolor': 'white',
        'pdf.fonttype': 42,
        'ps.fonttype': 42,
    })

    fig, (axL, axR) = plt.subplots(
        1, 2, figsize=(14.4, 5.8), gridspec_kw={'width_ratios': [1.0, 1.18]}
    )
    for ax in (axL, axR):
        ax.set_xlim(0.0, 1.0)
        ax.set_ylim(0.0, 1.0)
        ax.axis('off')

    # =========================================================================
    # Panel (a): Physically Isolated Dual-Link Hardware & Geometric Topology
    # =========================================================================
    axL.text(0.50, 0.985, '(a) Physically Isolated Dual-Link Architecture & Geometry',
             ha='center', va='top', fontsize=10.5, fontweight='bold', color='#111111')

    arena = FancyBboxPatch(
        (0.015, 0.025), 0.97, 0.92,
        boxstyle='round,pad=0.004,rounding_size=0.018',
        facecolor='#FAFCFE', edgecolor='#B8C4D0', linewidth=1.0, linestyle='--', zorder=1,
    )
    axL.add_patch(arena)
    axL.text(0.035, 0.048, '6-Plane Indoor Arena Geofence CBF (8 m × 6 m × 4.2 m)',
             fontsize=7.0, color='#5A6B7C', style='italic', zorder=2)

    # Top boxes: MoCap Host & Offline GT
    _box(
        axL, 0.04, 0.815, 0.45, 0.105,
        '5 GHz Private Wi-Fi MoCap Host',
        'Unicast self-localization (50–60 Hz → EKF2)\nChrony NTP master  (|Δt_clk| < 1 ms)',
        fc='#EAF4FB', ec='#0072B2', title_color='#004E7C', title_fs=7.6, body_fs=6.4,
    )
    _box(
        axL, 0.54, 0.815, 0.42, 0.105,
        'Offline Ground-Truth Recorder',
        'Payload tape recorded locally (120–240 Hz)\nNO online payload MoCap to Catcher B',
        fc='#FDF2F0', ec='#C0392B', title_color='#922B21', title_fs=7.6, body_fs=6.4,
    )
    _arrow(axL, (0.498, 0.868), (0.534, 0.868), color='#7F8C8D', lw=1.1, ls='--')

    # Ellipsoidal CBF Envelope centered on drone column (x=0.39)
    ellip = Ellipse(
        (0.39, 0.46), width=0.34, height=0.40,
        facecolor='#009E73', alpha=0.085, edgecolor='#009E73', linewidth=1.35, linestyle='-.', zorder=2,
    )
    axL.add_patch(ellip)
    axL.text(0.165, 0.455, 'Ellipsoidal CBF\na = 0.70 m\nc = 1.10 m\n(No Deadlock)',
             ha='center', va='center', fontsize=6.6, color='#006B4E', fontweight='bold',
             bbox=dict(boxstyle='round,pad=0.25', fc='white', ec='#009E73', alpha=0.95, lw=0.9), zorder=6)

    # Carrier A drone block
    _box(
        axL, 0.225, 0.625, 0.33, 0.112,
        'Carrier A (450 Quadrotor)',
        '180° Servo Gripper (<0.10 s)\n+ Microswitch GPIO Interrupt (t₀)',
        fc='#E8F1FA', ec='#0072B2', title_color='#004E7C', title_fs=7.6, body_fs=6.4, zorder=4,
    )
    # Forward-pitched escape arrow
    _arrow(axL, (0.562, 0.695), (0.695, 0.755), color='#0072B2', lw=1.55, style='-|>', ms=10.5)
    axL.text(0.705, 0.755, 'Forward-pitch\nclimb escape', fontsize=6.6, color='#004E7C',
             ha='left', va='center', fontweight='bold')

    # Falling cylindrical payload (x=0.39)
    cyl = FancyBboxPatch(
        (0.362, 0.465), 0.056, 0.062,
        boxstyle='round,pad=0.002,rounding_size=0.008',
        facecolor='#F5B041', edgecolor='#B9770E', linewidth=1.25, zorder=6,
    )
    axL.add_patch(cyl)
    axL.text(0.390, 0.496, 'm_p', ha='center', va='center', fontsize=7.2, fontweight='bold', color='#4A235A', zorder=7)

    # Payload info callout cleanly to the right of cylinder, left of radio box
    axL.text(0.558, 0.500, 'Identical cylinder\n100–300 g (opt. 500 g)\nWake: μ_aero + η_aero',
             ha='center', va='center', fontsize=6.2, color='#7E5109', linespacing=1.22,
             bbox=dict(boxstyle='round,pad=0.22', fc='#FEF9E7', ec='#D4AC0D', lw=0.8), zorder=6)
    _arrow(axL, (0.422, 0.496), (0.455, 0.496), color='#B9770E', lw=0.9, style='-', ls=':')

    # Fall trajectory arrows
    _arrow(axL, (0.390, 0.618), (0.390, 0.532), color='#B9770E', lw=1.4, ls='--')
    _arrow(axL, (0.390, 0.460), (0.390, 0.365), color='#B9770E', lw=1.55, ls='--')

    # Conical soft net polygon on top of Catcher B
    cone = Polygon(
        [(0.245, 0.355), (0.535, 0.355), (0.455, 0.278), (0.325, 0.278)],
        closed=True, facecolor='#D4EFDF', edgecolor='#1E8449', linewidth=1.35, zorder=5,
    )
    axL.add_patch(cone)
    axL.text(0.390, 0.318, 'Slack Conical Soft Net\n(Self-Centering, ≥5 cm gap)',
             ha='center', va='center', fontsize=6.2, fontweight='bold', color='#145A32', zorder=6)

    # Catcher B drone block
    _box(
        axL, 0.225, 0.155, 0.33, 0.112,
        'Catcher B (450 Quadrotor)',
        'z_B0 = 1.80 m,  a_dive = 1.6 m/s²\nCalibrated net lever arm r_net',
        fc='#E9F7EF', ec='#009E73', title_color='#0B5345', title_fs=7.6, body_fs=6.4, zorder=4,
    )

    # Floor line & clearance
    axL.plot([0.04, 0.955], [0.098, 0.098], color='#7F8C8D', linewidth=1.2, zorder=2)
    _arrow(axL, (0.200, 0.153), (0.200, 0.098), color='#5D6D7E', lw=1.0, style='<->', ms=7)
    axL.text(0.112, 0.126, 'z_B,min ≥ 0.81 m', fontsize=6.5, color='#34495E', ha='center', va='center')

    # Vertical gap Δz arrow cleanly placed between callout and radio box
    _arrow(axL, (0.688, 0.625), (0.688, 0.268), color='#34495E', lw=1.1, style='<->', ms=7.5)
    axL.text(0.688, 0.395, 'Adaptive\nΔz(m̂_p)\n1.35–1.55 m', fontsize=6.2, color='#2C3E50',
             ha='center', va='center',
             bbox=dict(boxstyle='round,pad=0.18', fc='#FAFCFE', ec='none', alpha=0.92), zorder=6)

    # Private Wi-Fi unicast arrows (left channel)
    _arrow(axL, (0.145, 0.810), (0.220, 0.690), color='#0072B2', lw=1.25, rad=0.16)
    axL.text(0.110, 0.765, 'planeA only', fontsize=6.4, color='#0072B2', ha='center', fontweight='bold',
             bbox=dict(boxstyle='round,pad=0.12', fc='#FAFCFE', ec='none', alpha=0.9))
    _arrow(axL, (0.065, 0.810), (0.220, 0.215), color='#0072B2', lw=1.25, rad=0.16)
    axL.text(0.062, 0.575, 'planeB only\n(no cross)', fontsize=6.2, color='#0072B2', ha='center', fontweight='bold',
             bbox=dict(boxstyle='round,pad=0.14', fc='#FAFCFE', ec='none', alpha=0.9))

    # Point-to-point 44 B radio link box (right side)
    _box(
        axL, 0.768, 0.175, 0.190, 0.445,
        '44 B Serial\nRadio Link',
        'Sole Inter-UAV\nChannel\n\n115200 bps\n15–20 Hz\nCRC16\nK=5 Burst\nseq_id Dedup\n\nd ≤ 0.25 s\nLoss ≤ 20%',
        fc='#FFF5E6', ec='#D55E00', title_color='#A04000',
        title_fs=7.6, body_fs=6.4, title_y_ratio=0.88, body_y_ratio=0.40, zorder=4,
    )
    _arrow(axL, (0.562, 0.650), (0.762, 0.575), color='#D55E00', lw=1.55, rad=-0.12)
    _arrow(axL, (0.762, 0.230), (0.562, 0.210), color='#D55E00', lw=1.55, rad=-0.10)

    # =========================================================================
    # Panel (b): Integrated C1–C5 Closed-Loop Dataflow & Safety Architecture
    # =========================================================================
    axR.text(0.50, 0.985, '(b) Integrated C1–C5 Decision, Control & Safety Architecture',
             ha='center', va='top', fontsize=10.5, fontweight='bold', color='#111111')

    # Carrier A zone
    zoneA = FancyBboxPatch(
        (0.015, 0.575), 0.97, 0.370,
        boxstyle='round,pad=0.004,rounding_size=0.018',
        facecolor='#F4F9FD', edgecolor='#5DADE2', linewidth=1.2, zorder=1,
    )
    axR.add_patch(zoneA)
    axR.text(0.035, 0.930, 'Carrier A Onboard Stack (Private planeA EKF2)',
             fontsize=8.0, fontweight='bold', color='#004E7C', va='top', zorder=2)

    _box(axR, 0.035, 0.740, 0.265, 0.145,
         'C3: Online RLS Mass ID',
         'Thrust-accel dynamics (λ = 0.96)\nm̂_p in 0.5 s  (RMSE < 5 g)\nSchedules Δz(m̂_p) & z_A0',
         fc='white', ec='#0072B2', title_fs=7.4, body_fs=6.3)

    _box(axR, 0.340, 0.740, 0.295, 0.145,
         'C1: Exact Rice Certificate',
         'Orthogonal downwash split:\nμ_aero → C3 debias;  σ_aero → σ_m\nT(ε, m̂_p, v_A) via Marcum-Q (T1)',
         fc='white', ec='#0072B2', title_fs=7.4, body_fs=6.3)

    _box(axR, 0.675, 0.740, 0.290, 0.145,
         'C2: Authoritative FSM',
         'lead > d_max + max(τ̄, T_b) + T_m\nSafe abort boundary t_abort\nK=5 COMMIT / ABORT / RELEASED',
         fc='white', ec='#0072B2', title_fs=7.4, body_fs=6.3)

    _box(axR, 0.035, 0.592, 0.445, 0.108,
         'C3: Aero-Debiased Intent Broadcast',
         'p_intent(t) = p_A + v_A(t − t_send + t_f) + μ_aero(m̂_p, v_A)',
         fc='#EAF2F8', ec='#2E86C1', title_fs=7.3, body_fs=6.1)

    _box(axR, 0.515, 0.592, 0.450, 0.108,
         'Gripper Actuation & Weight-Loss Escape',
         '0.2 s flat window → PWM @ t_pwm → Microswitch t₀\nInject −m̂_p g FF + forward-pitched accelerating climb',
         fc='#EAF2F8', ec='#2E86C1', title_fs=7.3, body_fs=6.1)

    _arrow(axR, (0.306, 0.812), (0.334, 0.812), color='#0072B2', lw=1.35)
    _arrow(axR, (0.641, 0.812), (0.669, 0.812), color='#0072B2', lw=1.35)
    _arrow(axR, (0.165, 0.734), (0.165, 0.706), color='#0072B2', lw=1.25)
    _arrow(axR, (0.450, 0.734), (0.390, 0.706), color='#0072B2', lw=1.25)
    _arrow(axR, (0.820, 0.734), (0.820, 0.706), color='#0072B2', lw=1.35)

    # Middle telemetry bus bar
    _box(
        axR, 0.035, 0.460, 0.930, 0.078,
        '44-Byte Binary Telemetry Bus  (USB-TTL 115200 bps, CRC16, Chrony Sync, K=5 Burst + seq_id Dedup)',
        'Carries: (t_send, p_A, v_A, m̂_p, t_rel_sched, COMMIT/RELEASED/ABORT)  |  Packet age τ = t_recv − t_send ≤ d_max',
        fc='#FEF5E7', ec='#D55E00', title_color='#A04000',
        title_fs=7.1, body_fs=6.1, title_y_ratio=0.69, body_y_ratio=0.29, lw=1.45,
    )
    _arrow(axR, (0.255, 0.586), (0.255, 0.544), color='#D55E00', lw=1.55)
    _arrow(axR, (0.745, 0.586), (0.745, 0.544), color='#D55E00', lw=1.55)

    # Catcher B zone
    zoneB = FancyBboxPatch(
        (0.015, 0.025), 0.97, 0.398,
        boxstyle='round,pad=0.004,rounding_size=0.018',
        facecolor='#F2FBF7', edgecolor='#48C9B0', linewidth=1.2, zorder=1,
    )
    axR.add_patch(zoneB)
    # Place zone B title cleanly at top-right so left/mid arrows do not cross it
    axR.text(0.965, 0.409, 'Catcher B Onboard Stack (Private planeB EKF2 — Zero Online Payload MoCap)',
             fontsize=7.7, fontweight='bold', color='#0B5345', ha='right', va='top', zorder=2)

    _box(axR, 0.035, 0.232, 0.275, 0.135,
         'Unilateral Vel. Prediction',
         'Idempotent RX + packet age τ\np̂_A = p_A + v_A τ  (O(d²) err)\nTimeout hover if no RELEASED',
         fc='white', ec='#009E73', title_color='#0B5345', title_fs=7.3, body_fs=6.2)

    _box(axR, 0.348, 0.232, 0.292, 0.135,
         'C4: Blind Ballistic & Soft Catch',
         'Drag + μ_aero(m̂_p, v₀) intercept\nGentle dive a_dive = 1.6 m/s²\nPre-tuned (K_d, D_d) + (+m̂_p g FF)',
         fc='white', ec='#009E73', title_color='#0B5345', title_fs=7.3, body_fs=6.2)

    _box(axR, 0.678, 0.232, 0.287, 0.135,
         'C5: Ellipsoidal Delay CBF',
         'Tightening Δ_h = 2ρ_E + ρ_E² (T2)\nAxis-decoupled Δ_ḣ & analytic proj.\n+ 6-plane arena geofence (T3)',
         fc='white', ec='#009E73', title_color='#0B5345', title_fs=7.3, body_fs=6.2)

    _box(axR, 0.065, 0.045, 0.870, 0.118,
         'Closed-Form Safe Velocity Command  v_B*  →  PX4 Inner Loop + Conical Soft Net',
         'Zero QP latency (<0.1 ms)  |  Forward invariance h(r) ≥ 0 (T3–T4)\nPhase 3: standard PX4 + passive self-centering   |   Phase 4 (opt.): bidirectional DShot INDI',
         fc='#E8F8F5', ec='#148F77', title_color='#0B5345',
         title_fs=7.4, body_fs=6.2, title_y_ratio=0.73, body_y_ratio=0.31)

    # Arrows from Telemetry Bus to Catcher B blocks (routed cleanly at x=0.14 and x=0.45, below/avoiding title)
    _arrow(axR, (0.145, 0.454), (0.145, 0.373), color='#D55E00', lw=1.55)
    _arrow(axR, (0.370, 0.454), (0.370, 0.373), color='#D55E00', lw=1.55)

    _arrow(axR, (0.316, 0.300), (0.342, 0.300), color='#009E73', lw=1.35)
    _arrow(axR, (0.646, 0.300), (0.672, 0.300), color='#009E73', lw=1.35)

    # Feed p̂_A directly to CBF
    _arrow(axR, (0.172, 0.226), (0.765, 0.226), color='#009E73', lw=1.1, ls='--', rad=0.11, zorder=4)
    axR.text(0.470, 0.193, 'p̂_A(t), v̂_A(t), τ', fontsize=6.5, color='#0B5345', ha='center',
             bbox=dict(boxstyle='round,pad=0.12', fc='#F2FBF7', ec='none'), zorder=6)
    _arrow(axR, (0.820, 0.226), (0.820, 0.170), color='#009E73', lw=1.55)

    fig.tight_layout(pad=0.30, w_pad=0.55)
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    png_path = OUT_DIR / 'fig_system_architecture.png'
    pdf_path = OUT_DIR / 'fig_system_architecture.pdf'
    fig.savefig(png_path, dpi=300, bbox_inches='tight', pad_inches=0.05)
    fig.savefig(pdf_path, bbox_inches='tight', pad_inches=0.05)
    plt.close(fig)
    return png_path, pdf_path


if __name__ == '__main__':
    p_png, p_pdf = build_figure()
    print(f'✅ 系统架构总图已生成: {p_png} & {p_pdf}')
