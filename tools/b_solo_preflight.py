#!/usr/bin/env python3
"""Live B-only acceptance receipt (SYSID 2, /px4_1/fmu). Reads PX4 params; never arms."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from payload_catch.b_action_geometry import load_b_action_geometry
from payload_catch.b_action_runtime import (
    B_ACTION_SCOPE,
    b_action_digest,
    b_code_digest,
    b_preflight_errors,
    load_b_flight_config,
)
from payload_catch.fcu_params import check_params
from tools.a_solo_preflight import decode_parameter, write_report


def live_b_parameters(connection):
    from pymavlink import mavutil

    link = mavutil.mavlink_connection(connection, source_system=254, source_component=190)
    try:
        hb = None
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            link.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_GCS,
                mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                0,
                0,
                0,
                0,
            )
            msg = link.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
            if msg is not None:
                if (
                    msg.type == mavutil.mavlink.MAV_TYPE_GCS
                    and msg.autopilot == mavutil.mavlink.MAV_AUTOPILOT_INVALID
                ):
                    continue
                if msg.get_srcSystem() != 2 or msg.get_srcComponent() != 1 or msg.autopilot != 12:
                    raise RuntimeError("connection is not PX4 B SYSID2/component1")
                hb = msg
                break
        if hb is None:
            raise RuntimeError("B heartbeat missing")
        link.mav.command_long_send(2, 1, 512, 0, 148, 0, 0, 0, 0, 0, 0)
        version = None
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            msg = link.recv_match(type="AUTOPILOT_VERSION", blocking=True, timeout=0.5)
            if msg and msg.get_srcSystem() == 2 and msg.get_srcComponent() == 1:
                version = msg
                break
        if version is None:
            raise RuntimeError("parameter encoding capability unknown")
        bytewise = bool(
            version.capabilities & mavutil.mavlink.MAV_PROTOCOL_CAPABILITY_PARAM_ENCODE_BYTEWISE
        )
        ccast = bool(
            version.capabilities & mavutil.mavlink.MAV_PROTOCOL_CAPABILITY_PARAM_ENCODE_C_CAST
        )
        if bytewise == ccast:
            raise RuntimeError("ambiguous / unsupported parameter encoding")
        link.mav.param_request_list_send(2, 1)
        parameters, indices, expected = {}, {}, None
        deadline = time.monotonic() + 45
        while time.monotonic() < deadline:
            msg = link.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
            if msg is None or msg.get_srcSystem() != 2 or msg.get_srcComponent() != 1:
                continue
            if expected is not None and msg.param_count != expected:
                raise RuntimeError("parameter count changed")
            expected = msg.param_count
            key = msg.param_id
            if isinstance(key, bytes):
                key = key.decode("ascii")
            key = key.rstrip("\0")
            if key == "_HASH_CHECK":
                if msg.param_index != 65535 or msg.param_type != 5:
                    raise RuntimeError("invalid PX4 parameter hash metadata")
                continue
            if not 0 <= msg.param_index < expected:
                raise RuntimeError("parameter index invalid")
            value = decode_parameter(msg.param_value, msg.param_type, bytewise)
            if (msg.param_index in indices and indices[msg.param_index] != key) or (
                key in parameters and parameters[key] != value
            ):
                raise RuntimeError("parameter snapshot changed")
            indices[msg.param_index], parameters[key] = key, value
            if expected and len(indices) == expected:
                break
        if not expected or set(indices) != set(range(expected)) or len(parameters) != expected:
            raise RuntimeError("parameter list incomplete")
        return parameters
    finally:
        link.close()


def b_parameter_issues(parameters, cfg):
    rows = [
        x.__dict__
        for x in check_params(
            parameters,
            "outdoor" if cfg.gps else "indoor",
            require_complete=True,
            require_battery=cfg.require_battery,
        )
    ]
    exact = dict(MAV_SYS_ID=2, CBRK_FLIGHTTERM=0)
    for name, expected in exact.items():
        actual = parameters.get(name)
        rows.append(
            dict(
                name=name,
                level="ok" if actual == expected else "fail",
                detail=f"expected {expected}, got {actual}",
            )
        )
    bounds = dict(
        MPC_THR_MIN=(0.05, 0.5),
        MPC_THR_HOVER=(0.1, 0.7),
        MPC_TKO_SPEED=(0.1, 0.5),
        MPC_LAND_SPEED=(0.1, 0.5),
        MPC_Z_VEL_MAX_UP=(cfg.climb_speed, 1.5),
        MPC_Z_VEL_MAX_DN=(0.1, 1.0),
        MPC_TILTMAX_AIR=(10.0, cfg.max_tilt_deg),
        COM_DISARM_LAND=(0.1, 5.0),
    )
    for name, (lo, hi) in bounds.items():
        actual = parameters.get(name)
        valid = type(actual) in (int, float) and math.isfinite(actual) and lo <= actual <= hi
        rows.append(
            dict(
                name=name,
                level="ok" if valid else "fail",
                detail=f"acceptance range [{lo}, {hi}], got {actual}",
            )
        )
    return rows


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--config", required=True)
    ap.add_argument("--action-config", required=True)
    ap.add_argument("--host-profile", required=True)
    ap.add_argument("--mavlink", required=True, help="dedicated B read endpoint")
    ap.add_argument("--out", required=True)
    args = ap.parse_args()

    write_report(
        args.out,
        dict(
            schema=B_ACTION_SCOPE,
            passed=False,
            checked_at=time.time(),
            issues=["preflight in progress"],
        ),
    )
    errors, parameters, rows = [], {}, []
    try:
        cfg = load_b_flight_config(args.config)
        geometry = load_b_action_geometry(args.action_config)
        action_hash = b_action_digest(args.action_config)
        if (
            cfg.xy_speed < geometry.max_horizontal_speed_m_s
            or cfg.climb_speed < geometry.max_vertical_speed_m_s
        ):
            raise ValueError("B action flight config speed limits do not cover action geometry")
        from payload_catch.b_action_node import BHealth
        from payload_catch.solo_validation_node import check_runtime, local_identity

        identity = local_identity()
        errors += cfg.site_errors(identity)
        errors += check_runtime(ROOT, args.host_profile, role="b")
        if args.mavlink == "passive:eno1":
            import os
            import subprocess
            env = dict(os.environ, PYTHONPATH=str(ROOT) + ":" + os.environ.get("PYTHONPATH", ""))
            proc = subprocess.run(
                [
                    "sudo", "-n", "/usr/bin/env",
                    "PYTHONPATH=" + env["PYTHONPATH"],
                    "/usr/bin/python3", str(ROOT / "tools/b_solo_parameters_passive.py"),
                ],
                capture_output=True, text=True, timeout=60,
                encoding="utf-8", errors="replace", shell=False,
            )
            if proc.returncode:
                raise RuntimeError("passive B parameter read failed: " + proc.stderr.strip())
            parameters = json.loads(proc.stdout)
        else:
            parameters = live_b_parameters(args.mavlink)
        rows = b_parameter_issues(parameters, cfg)
        errors += [r["name"] + ": " + r["detail"] for r in rows if r["level"] == "fail"]

        import rclpy
        from rclpy.node import Node

        rclpy.init(args=[])
        node = Node("b_solo_readonly_preflight")
        try:
            health = BHealth(
                node,
                b_mocap_topic=geometry.b_mocap_topic,
                a_mocap_topic=geometry.a_mocap_topic,
                require_battery=cfg.require_battery,
            )
            deadline, good_since, live_errors = time.monotonic() + 8, None, ["no B telemetry"]
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.03)
                snapshot, telemetry = health.observe()
                live_errors = b_preflight_errors(snapshot, telemetry, cfg)
                if live_errors:
                    good_since = None
                elif good_since is None:
                    good_since = time.monotonic()
                elif time.monotonic() - good_since >= 3:
                    break
            errors += live_errors
            if good_since is None or time.monotonic() - good_since < 3:
                errors.append("B live health did not pass continuously for 3 seconds")
        finally:
            node.destroy_node()
            rclpy.shutdown()

        report = dict(
            schema=B_ACTION_SCOPE,
            scope=B_ACTION_SCOPE,
            passed=not errors,
            checked_at=time.time(),
            drone_ids=[1],
            system_id=2,
            battery_min=0.4 if cfg.require_battery else 0.0,
            rc=True,
            gps=cfg.gps,
            release_allowed=False,
            config_digest=cfg.digest,
            code_digest=b_code_digest(ROOT),
            action_digest=action_hash,
            identity=identity,
            params_checked=[1] if not errors else [],
            param_profile="outdoor" if cfg.gps else "indoor",
            params_sha256=hashlib.sha256(
                json.dumps(parameters, sort_keys=True, allow_nan=False).encode()
            ).hexdigest(),
            issues=errors,
            parameter_checks=rows,
        )
    except Exception as exc:
        report = dict(
            schema=B_ACTION_SCOPE,
            passed=False,
            checked_at=time.time(),
            issues=errors + [type(exc).__name__ + ": " + str(exc)],
        )
    write_report(args.out, report)
    if parameters:
        write_report(str(args.out) + ".params.json", parameters)
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
