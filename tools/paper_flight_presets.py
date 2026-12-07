#!/usr/bin/env python3
"""Paper flight experiment presets (S6-S9) for real dual-link Jetson flights.

Generates deterministic `ros2 launch payload_catch catch_real_launch.py` arguments
and `ros2 bag record` topic lists for every Stage 5 experiment in PROGRESS_PLAN.md:
  - S6: Solo Drone B soft-net catch (100/200/300 g, no Drone A / no servo needed)
  - S7: Solo Drone A RLS mass identification & wake calibration
  - S8: Dual-drone main ablations, 3 external baselines, and ABORT safety demo
  - S9: Blind 100/200/300 g trials & 20% packet-loss burst-redundancy stress test

Pure Python (zero ROS dependency). Never weakens release_guard or safety gates.
"""
from __future__ import annotations

import argparse
import json
import shlex
import sys
from dataclasses import dataclass, field
from typing import Dict, List, Optional

# Verified real hardware USB-Mesh endpoints (BOARD.md / S4)
USB_MESH_ENDPOINTS = {
    "a": {
        "telemetry_local_host": "192.168.1.101",
        "telemetry_local_port": "15002",
        "telemetry_peer_host": "192.168.1.103",
        "telemetry_peer_port": "15001",
    },
    "b": {
        "telemetry_local_host": "192.168.1.103",
        "telemetry_local_port": "15001",
        "telemetry_peer_host": "192.168.1.101",
        "telemetry_peer_port": "15002",
    },
}

# Verified real B net geometry & radio calibration (BOARD.md)
BASE_PAPER_PARAMS: Dict[str, str] = {
    "paper_mode": "true",
    "telemetry_bridge_enable": "true",
    "telemetry_transport": "udp",
    "telemetry_k_burst": "5",
    "telemetry_burst_dt_s": "0.03",
    "telemetry_inject_delay_s": "0.0",
    "telemetry_inject_jitter_s": "0.0",
    "telemetry_inject_drop_prob": "0.0",
    "preflight_require_gps": "false",
    "a_require_battery": "true",
    "b_require_battery": "false",
    "coord_mode": "handshake",
    "release_gate_mode": "certificate",
    "keepout_mode": "ellipsoid_cbf",
    "room_fence_cbf": "true",
    "blind_ballistic_intercept": "true",
    "aero_debias_enable": "true",
    "use_abs_sigma": "false",
    "online_mass_id": "true",
    "adaptive_gap_enable": "true",
    "weight_loss_ff_enable": "true",
    "escape_pitch_forward": "true",
    "admittance_soft_catch": "true",
    "a_dive": "1.6",
    "b_base_alt": "1.80",
    "payload_mass_init": "0.20",
    "m_hat_prior": "0.20",
    "comm_delay_max_s": "0.02",
    "servo_delay_mean_s": "0.8106",
    "sigma_tau_servo": "0.0504",
    "release_fuse_margin_s": "0.25",
    "funnel_mouth_radius": "0.25",
    "funnel_eff_radius": "0.22",
    "funnel_depth": "0.08",
    "net_lever_arm_ned": "[0.0, 0.0, -0.27]",
}

BAG_TOPICS_A = [
    "/fmu/out/vehicle_local_position",
    "/fmu/out/vehicle_attitude",
    "/fmu/out/vehicle_status",
    "/fmu/in/trajectory_setpoint",
    "/fmu/in/vehicle_thrust_setpoint",
    "/drone_a/state",
    "/drone_a/mass_estimate",
    "/coord/intent",
    "/coord/commit",
    "/coord/released",
    "/coord/abort",
    "/payload/authorized_release",
    "/telemetry_bridge/stats",
]

BAG_TOPICS_B = [
    "/px4_1/fmu/out/vehicle_local_position",
    "/px4_1/fmu/out/vehicle_attitude",
    "/px4_1/fmu/out/vehicle_status",
    "/px4_1/fmu/in/trajectory_setpoint",
    "/drone_b/ready",
    "/drone_b/catch_state",
    "/payload/contact",
    "/payload/caught",
    "/coord/intent",
    "/coord/commit",
    "/coord/released",
    "/coord/abort",
    "/safety/keepout_h",
    "/telemetry_bridge/stats",
]


@dataclass(frozen=True)
class FlightPreset:
    name: str
    stage: str
    roles: tuple[str, ...]
    description: str
    overrides: Dict[str, str] = field(default_factory=dict)


def _build_presets() -> Dict[str, FlightPreset]:
    items = [
        FlightPreset(
            name="s6_b_solo_catch",
            stage="S6",
            roles=("b",),
            description="Solo Drone B soft-net catch (100/200/300g manual drop, no Drone A/servo)",
            overrides={
                "telemetry_bridge_enable": "false",
                "coord_mode": "standalone",
                "a_dive": "1.6",
                "b_base_alt": "1.80",
                "admittance_soft_catch": "true",
                "contact_detect": "true",
            },
        ),
        FlightPreset(
            name="s7_a_solo_mass_id",
            stage="S7",
            roles=("a",),
            description="Solo Drone A hover/cruise RLS mass ID & forward escape (no dual flight)",
            overrides={
                "telemetry_bridge_enable": "false",
                "online_mass_id": "true",
                "weight_loss_ff_enable": "true",
                "escape_pitch_forward": "true",
            },
        ),
        FlightPreset(
            name="s8_full_proposed",
            stage="S8",
            roles=("a", "b"),
            description="Full Proposed (C1-C5) at native radio delay (P99=3.67ms)",
            overrides={
                "comm_delay_max_s": "0.02",
                "telemetry_inject_delay_s": "0.0",
            },
        ),
        FlightPreset(
            name="s8_full_delayed_200ms",
            stage="S8",
            roles=("a", "b"),
            description="Full Proposed (C1-C5) with 200ms FIFO injected comm delay",
            overrides={
                "comm_delay_max_s": "0.20",
                "telemetry_inject_delay_s": "0.20",
            },
        ),
        FlightPreset(
            name="s8_abl_state_only",
            stage="S8",
            roles=("a", "b"),
            description="Ablation: State-only broadcast without Intent/Commit certificate gate (d=0.20s)",
            overrides={
                "comm_delay_max_s": "0.20",
                "telemetry_inject_delay_s": "0.20",
                "release_gate_mode": "heuristic",
                "coord_mode": "direct",
            },
        ),
        FlightPreset(
            name="s8_abl_no_aero_debias",
            stage="S8",
            roles=("a", "b"),
            description="Ablation: Full Proposed without downwash mean debiasing (d=0.20s)",
            overrides={
                "comm_delay_max_s": "0.20",
                "telemetry_inject_delay_s": "0.20",
                "aero_debias_enable": "false",
            },
        ),
        FlightPreset(
            name="s8_ext1_pure_ballistic_mpc",
            stage="S8",
            roles=("a", "b"),
            description="External Baseline 1: Pure ballistic intercept without aero debias or mass ID (d=0.20s)",
            overrides={
                "comm_delay_max_s": "0.20",
                "telemetry_inject_delay_s": "0.20",
                "aero_debias_enable": "false",
                "online_mass_id": "false",
                "adaptive_gap_enable": "false",
                "admittance_soft_catch": "false",
                "release_gate_mode": "heuristic",
            },
        ),
        FlightPreset(
            name="s8_ext2_undelayed_spherical_cbf",
            stage="S8",
            roles=("a", "b"),
            description="External Baseline 2: Undelayed spherical CBF / repulse without delay margin (d=0.20s)",
            overrides={
                "comm_delay_max_s": "0.0",
                "telemetry_inject_delay_s": "0.20",
                "keepout_mode": "repulse",
            },
        ),
        FlightPreset(
            name="s8_ext3_fixed_pid",
            stage="S8",
            roles=("a", "b"),
            description="External Baseline 3: Fixed-gain tracking without mass ID, feedforward, or debias (d=0.20s)",
            overrides={
                "comm_delay_max_s": "0.20",
                "telemetry_inject_delay_s": "0.20",
                "online_mass_id": "false",
                "adaptive_gap_enable": "false",
                "weight_loss_ff_enable": "false",
                "admittance_soft_catch": "false",
                "aero_debias_enable": "false",
            },
        ),
        FlightPreset(
            name="s8_abort_demo",
            stage="S8",
            roles=("a", "b"),
            description="Safety Demo: Link-loss / latch-timeout ABORT fuse verification",
            overrides={
                "comm_delay_max_s": "0.05",
                "release_fuse_margin_s": "0.25",
            },
        ),
        FlightPreset(
            name="s9_blind_nominal",
            stage="S9",
            roles=("a", "b"),
            description="Blind 100/200/300g trials with fixed controller parameters (nominal radio)",
            overrides={
                "comm_delay_max_s": "0.02",
                "payload_mass_init": "0.20",
                "m_hat_prior": "0.20",
                "online_mass_id": "true",
                "adaptive_gap_enable": "true",
            },
        ),
        FlightPreset(
            name="s9_loss_20pct",
            stage="S9",
            roles=("a", "b"),
            description="Packet-loss stress test: 20% drop probability with K=5 burst redundancy",
            overrides={
                "comm_delay_max_s": "0.05",
                "telemetry_inject_drop_prob": "0.20",
                "telemetry_k_burst": "5",
            },
        ),
        FlightPreset(
            name="s9_loss_20pct_k1",
            stage="S9",
            roles=("a", "b"),
            description="Packet-loss control: 20% drop probability with K=1 (no burst redundancy)",
            overrides={
                "comm_delay_max_s": "0.05",
                "telemetry_inject_drop_prob": "0.20",
                "telemetry_k_burst": "1",
            },
        ),
    ]
    return {p.name: p for p in items}


PRESETS: Dict[str, FlightPreset] = _build_presets()


def resolve_preset_params(
    preset_name: str,
    role: str,
    aero_calib_file: str = "",
    fleet_config: str = "",
    release_id: str = "",
    extra_delay_s: Optional[float] = None,
    extra_drop_prob: Optional[float] = None,
    mass_prior_kg: Optional[float] = None,
) -> Dict[str, str]:
    if preset_name not in PRESETS:
        raise KeyError(f"Unknown preset '{preset_name}'. Available: {', '.join(PRESETS)}")
    if role not in ("a", "b"):
        raise ValueError(f"role must be 'a' or 'b', got '{role}'")
    preset = PRESETS[preset_name]
    if role not in preset.roles:
        raise ValueError(f"Preset '{preset_name}' supports roles {preset.roles}, not '{role}'")

    params = dict(BASE_PAPER_PARAMS)
    params.update(USB_MESH_ENDPOINTS[role])
    params["deployment_role"] = role
    params.update(preset.overrides)

    if aero_calib_file:
        params["aero_calib_file"] = aero_calib_file
    if fleet_config:
        params["fleet_config"] = fleet_config
    if release_id:
        params["release_id"] = release_id
    if extra_delay_s is not None:
        if extra_delay_s < 0.0:
            raise ValueError("extra_delay_s must be >= 0")
        params["telemetry_inject_delay_s"] = f"{extra_delay_s:.3f}"
        params["comm_delay_max_s"] = f"{max(float(params['comm_delay_max_s']), extra_delay_s):.3f}"
    if extra_drop_prob is not None:
        if not (0.0 <= extra_drop_prob < 1.0):
            raise ValueError("extra_drop_prob must be in [0, 1)")
        params["telemetry_inject_drop_prob"] = f"{extra_drop_prob:.3f}"
    if mass_prior_kg is not None:
        if mass_prior_kg <= 0.0:
            raise ValueError("mass_prior_kg must be > 0")
        params["payload_mass_init"] = f"{mass_prior_kg:.3f}"
        params["m_hat_prior"] = f"{mass_prior_kg:.3f}"
    return params


def build_launch_command(params: Dict[str, str]) -> List[str]:
    cmd = ["ros2", "launch", "payload_catch", "catch_real_launch.py"]
    for key in sorted(params.keys()):
        cmd.append(f"{key}:={params[key]}")
    return cmd


def bag_topics_for_role(role: str) -> List[str]:
    if role == "a":
        return list(BAG_TOPICS_A)
    if role == "b":
        return list(BAG_TOPICS_B)
    raise ValueError(f"role must be 'a' or 'b', got '{role}'")


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Resolve paper flight experiment presets (S6-S9).")
    parser.add_argument("--list", action="store_true", help="List all available presets.")
    parser.add_argument("--preset", type=str, help="Preset name.")
    parser.add_argument("--role", choices=("a", "b"), help="Aircraft role (a or b).")
    parser.add_argument("--aero-calib", type=str, default="", help="Path to aero calibration JSON/YAML.")
    parser.add_argument("--fleet-config", type=str, default="", help="Fleet YAML path for real launch.")
    parser.add_argument("--release-id", type=str, default="", help="Verified 64-hex release ID.")
    parser.add_argument("--delay", type=float, default=None, help="Override injected comm delay (s).")
    parser.add_argument("--drop", type=float, default=None, help="Override injected packet drop prob.")
    parser.add_argument("--mass-prior", type=float, default=None, help="Override mass prior (kg).")
    parser.add_argument("--format", choices=("shell", "args", "json", "bag-topics"), default="shell")
    args = parser.parse_args(argv)

    if args.list:
        for p in PRESETS.values():
            print(f"{p.name:30s} [{p.stage}] roles={','.join(p.roles):3s}  {p.description}")
        return 0

    if not args.preset or not args.role:
        parser.error("--preset and --role are required unless --list is specified.")

    params = resolve_preset_params(
        preset_name=args.preset,
        role=args.role,
        aero_calib_file=args.aero_calib,
        fleet_config=args.fleet_config,
        release_id=args.release_id,
        extra_delay_s=args.delay,
        extra_drop_prob=args.drop,
        mass_prior_kg=args.mass_prior,
    )
    cmd = build_launch_command(params)

    if args.format == "shell":
        print(" ".join(shlex.quote(c) for c in cmd))
    elif args.format == "args":
        print("\n".join(cmd[4:]))
    elif args.format == "bag-topics":
        print(" ".join(bag_topics_for_role(args.role)))
    elif args.format == "json":
        print(
            json.dumps(
                {
                    "preset": args.preset,
                    "role": args.role,
                    "params": params,
                    "launch_cmd": cmd,
                    "bag_topics": bag_topics_for_role(args.role),
                },
                indent=2,
            )
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
