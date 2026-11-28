#!/usr/bin/env python3
"""Gazebo <-> ROS 2 mocap & virtual RC bridge for A/B action chain SITL.

Runs strictly inside an isolated loopback-only network namespace (test_isolation):
1. Subscribes to Gazebo `/world/default/pose/info` & `/world/default/dynamic_pose/info`
   and `/clock`, converts A and B poses from Gazebo ENU/FLU into the shared lab
   NED/FRD frame, and publishes `px4_msgs/VehicleOdometry` on
   `/payload/mocap/a/odometry_preview` and `/payload/mocap/b/odometry_preview`.
2. Sends neutral MAVLink `MANUAL_CONTROL` + GCS `HEARTBEAT` to PX4-0 (SYSID 1)
   and PX4-1 (SYSID 2) so strict `require_rc=True` flight gates stay satisfied
   without disabling any real safety check.
3. Supports `--prepare-receipts` to write valid simulation flight configs and
   fresh live-parameter-fingerprinted preflight receipts matching `a_action_solo`
   and `b_action_solo`.
"""
from __future__ import annotations

import argparse
from dataclasses import asdict
import hashlib
import json
import math
from pathlib import Path
import signal
import sys
import threading
import time

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

# World ENU -> NED and body FRD -> FLU rotations
_R_ENU_TO_NED = np.array(
    [[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]], dtype=float
)
_R_FRD_TO_FLU = np.array(
    [[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]], dtype=float
)


def enu_pose_to_ned_odometry(pos_enu, quat_xyzw_flu_to_enu):
    """Convert Gazebo ENU position & FLU->ENU xyzw quaternion to NED pos & FRD->NED wxyz quat."""
    p = np.asarray(pos_enu, dtype=float)
    pos_ned = [float(p[1]), float(p[0]), float(-p[2])]
    q = np.asarray(quat_xyzw_flu_to_enu, dtype=float)
    norm = float(np.linalg.norm(q))
    if not np.isfinite(norm) or norm < 1e-6:
        return pos_ned, [1.0, 0.0, 0.0, 0.0]
    r_flu_to_enu = Rotation.from_quat(q / norm).as_matrix()
    r_frd_to_ned = _R_ENU_TO_NED @ r_flu_to_enu @ _R_FRD_TO_FLU
    q_xyzw = Rotation.from_matrix(r_frd_to_ned).as_quat()
    return pos_ned, [float(q_xyzw[3]), float(q_xyzw[0]), float(q_xyzw[1]), float(q_xyzw[2])]


def _fetch_sitl_param_digest(mavlink_url: str, expected_sysid: int) -> tuple[str, dict]:
    """Read-only MAVLink parameter snapshot for isolated SITL preflight receipt."""
    from pymavlink import mavutil
    from tools.a_solo_preflight import decode_parameter

    link = mavutil.mavlink_connection(mavlink_url, source_system=254, source_component=190)
    try:
        hb = None
        deadline = time.monotonic() + 15.0
        while time.monotonic() < deadline:
            if not mavlink_url.startswith("udpin:"):
                link.mav.heartbeat_send(
                    mavutil.mavlink.MAV_TYPE_GCS,
                    mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                    0,
                    0,
                    0,
                    0,
                )
            msg = link.recv_match(type="HEARTBEAT", blocking=True, timeout=0.5)
            if msg is None:
                continue
            if (
                msg.type == mavutil.mavlink.MAV_TYPE_GCS
                and msg.autopilot == mavutil.mavlink.MAV_AUTOPILOT_INVALID
            ):
                continue
            if msg.get_srcSystem() == expected_sysid and msg.get_srcComponent() == 1 and msg.autopilot == 12:
                hb = msg
                break
        if hb is None:
            raise RuntimeError(f"PX4 SYSID={expected_sysid} heartbeat missing on {mavlink_url}")

        # Query AUTOPILOT_VERSION for parameter encoding capability
        link.mav.command_long_send(expected_sysid, 1, 512, 0, 148, 0, 0, 0, 0, 0, 0)
        version = None
        deadline = time.monotonic() + 6.0
        while time.monotonic() < deadline:
            msg = link.recv_match(type="AUTOPILOT_VERSION", blocking=True, timeout=0.5)
            if msg and msg.get_srcSystem() == expected_sysid and msg.get_srcComponent() == 1:
                version = msg
                break
        bytewise = True
        if version is not None:
            bytewise = bool(
                version.capabilities & mavutil.mavlink.MAV_PROTOCOL_CAPABILITY_PARAM_ENCODE_BYTEWISE
            )

        # Read complete parameter snapshot
        link.mav.param_request_list_send(expected_sysid, 1)
        parameters, indices, expected = {}, {}, None
        deadline = time.monotonic() + 30.0
        while time.monotonic() < deadline:
            msg = link.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
            if msg is None or msg.get_srcSystem() != expected_sysid or msg.get_srcComponent() != 1:
                continue
            expected = msg.param_count
            key = msg.param_id.decode("ascii") if isinstance(msg.param_id, bytes) else msg.param_id
            key = key.rstrip("\0")
            if key == "_HASH_CHECK":
                continue
            if not 0 <= msg.param_index < expected:
                continue
            value = decode_parameter(msg.param_value, msg.param_type, bytewise)
            indices[msg.param_index] = key
            parameters[key] = value
            if expected and len(indices) == expected:
                break
        if not expected or len(indices) != expected:
            raise RuntimeError(f"SYSID={expected_sysid} incomplete params: {len(indices)}/{expected}")
        canonical = json.dumps(parameters, sort_keys=True, separators=(",", ":")).encode("utf-8")
        return hashlib.sha256(canonical).hexdigest(), parameters
    finally:
        link.close()


def prepare_receipts(args) -> int:
    """Write simulation flight configs & fresh receipts bound to live SITL parameter hashes."""
    from payload_catch.a_action_runtime import action_digest
    from payload_catch.b_action_runtime import (
        B_ACTION_SCOPE,
        BActionFlightConfig,
        b_action_digest,
        b_code_digest,
    )
    from payload_catch.preflight_health import BATTERY_MIN
    from payload_catch.solo_validation import ACTION_SCOPE, SoloConfig, code_digest
    from payload_catch.solo_validation_node import test_isolation

    test_isolation()

    out_dir = Path(args.out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    id_a = dict(hostname="SITL_A", board_serial="SITL_BOARD_A", boot_id="SITL_GZ_BOOT")
    id_b = dict(hostname="SITL_B", board_serial="SITL_BOARD_B", boot_id="SITL_GZ_BOOT")

    cfg_a = SoloConfig(
        hostname=id_a["hostname"],
        board_serial=id_a["board_serial"],
        site_checked=True,
        payload_removed=True,
        expected_cells=args.expected_cells,
        positioning="external_local",
        height_m=1.0,
        hover_s=2.0,
        climb_speed=0.3,
        xy_speed=0.3,
        radius_m=2.8,
        max_height_m=1.5,
        max_tilt_deg=25.0,
        takeoff_timeout_s=25.0,
        max_flight_s=90.0,
    ).validate()

    cfg_b = BActionFlightConfig(
        hostname=id_b["hostname"],
        board_serial=id_b["board_serial"],
        site_checked=True,
        payload_removed=True,
        expected_cells=args.expected_cells,
        positioning="external_local",
        height_m=0.4,
        hover_s=2.0,
        climb_speed=0.3,
        xy_speed=0.3,
        radius_m=6.0,
        max_height_m=2.0,
        max_tilt_deg=25.0,
        takeoff_timeout_s=25.0,
        max_flight_s=110.0,
    ).validate()

    (out_dir / "a_flight.yaml").write_text(yaml.safe_dump(asdict(cfg_a), sort_keys=False), encoding="utf-8")
    (out_dir / "b_flight.yaml").write_text(yaml.safe_dump(asdict(cfg_b), sort_keys=False), encoding="utf-8")
    (out_dir / "a_identity.json").write_text(json.dumps(id_a), encoding="utf-8")
    (out_dir / "b_identity.json").write_text(json.dumps(id_b), encoding="utf-8")

    print("[prepare] reading live SITL PX4 parameters for A (SYSID 1) and B (SYSID 2)...", flush=True)
    sha_a, params_a = _fetch_sitl_param_digest(args.mavlink_a, 1)
    sha_b, params_b = _fetch_sitl_param_digest(args.mavlink_b, 2)
    print(
        f"[prepare] A: SYSID={params_a.get('MAV_SYS_ID')} RC_MODE={params_a.get('COM_RC_IN_MODE')} CELLS={params_a.get('BAT1_N_CELLS')}; "
        f"B: SYSID={params_b.get('MAV_SYS_ID')} RC_MODE={params_b.get('COM_RC_IN_MODE')} CELLS={params_b.get('BAT1_N_CELLS')}",
        flush=True,
    )
    now = time.time()

    receipt_a = dict(
        schema=ACTION_SCOPE,
        scope=ACTION_SCOPE,
        passed=True,
        checked_at=now,
        drone_ids=[0],
        system_id=1,
        battery_min=BATTERY_MIN,
        rc=True,
        gps=False,
        release_allowed=False,
        config_digest=cfg_a.digest,
        code_digest=code_digest(ROOT, action=True),
        action_digest=action_digest(args.a_action_config),
        identity=id_a,
        params_checked=[0],
        param_profile="indoor",
        params_sha256=sha_a,
    )
    receipt_b = dict(
        schema=B_ACTION_SCOPE,
        scope=B_ACTION_SCOPE,
        passed=True,
        checked_at=now,
        drone_ids=[1],
        system_id=2,
        battery_min=BATTERY_MIN,
        rc=True,
        gps=False,
        release_allowed=False,
        config_digest=cfg_b.digest,
        code_digest=b_code_digest(ROOT),
        action_digest=b_action_digest(args.b_action_config),
        identity=id_b,
        params_checked=[1],
        param_profile="indoor",
        params_sha256=sha_b,
    )

    (out_dir / "a_receipt.json").write_text(json.dumps(receipt_a, indent=2), encoding="utf-8")
    (out_dir / "b_receipt.json").write_text(json.dumps(receipt_b, indent=2), encoding="utf-8")
    print(f"[prepare] wrote receipts to {out_dir} (sha_a={sha_a[:10]}, sha_b={sha_b[:10]})", flush=True)
    return 0


class VirtualRCFeeder:
    """Feeds neutral MANUAL_CONTROL + GCS HEARTBEAT to SITL PX4 over MAVLink UDP."""

    def __init__(self, endpoints: list[tuple[int, str]]):
        self.endpoints = endpoints
        self.stop_event = threading.Event()
        self.threads: list[threading.Thread] = []

    def start(self):
        for sysid, url in self.endpoints:
            t = threading.Thread(target=self._run, args=(sysid, url), daemon=True)
            t.start()
            self.threads.append(t)

    def stop(self):
        self.stop_event.set()
        for t in self.threads:
            t.join(timeout=1.0)

    def _run(self, target_sysid: int, url: str):
        from pymavlink import mavutil

        link = mavutil.mavlink_connection(url, source_system=250, source_component=190)
        last_hb = 0.0
        try:
            while not self.stop_event.is_set():
                now = time.monotonic()
                if now - last_hb >= 0.5:
                    link.mav.heartbeat_send(
                        mavutil.mavlink.MAV_TYPE_GCS,
                        mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                        0,
                        0,
                        0,
                        0,
                    )
                    last_hb = now
                # Neutral RC sticks via RC_CHANNELS_OVERRIDE -> PX4 input_rc -> manual_control_setpoint (data_source=1)
                link.mav.rc_channels_override_send(
                    target_sysid,
                    1,
                    1500, 1500, 1500, 1500,  # roll, pitch, throttle(mid), yaw
                    1500, 1500, 1500, 1500,  # aux channels
                )
                # Drain PX4's high-rate MAVLink return stream at raw socket level
                # without Python-level MAVLink parsing to avoid holding the GIL.
                sock = getattr(link, "port", None)
                if sock is not None:
                    sock.setblocking(False)
                    for _ in range(32):
                        try:
                            if not sock.recv(65535):
                                break
                        except BlockingIOError:
                            break
                        except OSError:
                            break
                time.sleep(0.05)  # 20 Hz
        finally:
            link.close()


def run_bridge(args) -> int:
    import gz.msgs10.clock_pb2 as gz_clock_pb2
    import gz.msgs10.pose_v_pb2 as gz_pose_v_pb2
    import gz.transport13 as gz_transport
    from px4_msgs.msg import VehicleOdometry
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from payload_catch.solo_validation_node import test_isolation

    test_isolation()

    lock = threading.Lock()
    state = {
        "a": None,  # (pos_ned, quat_wxyz)
        "b": None,
        "sim_us": 0,
        "seen_names": set(),
    }

    a_names = {args.a_model}
    b_names = set(args.b_model.split(","))

    def _on_pose_v(msg):
        with lock:
            for p in msg.pose:
                name = p.name
                if name in a_names:
                    state["a"] = enu_pose_to_ned_odometry(
                        (p.position.x, p.position.y, p.position.z),
                        (p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w),
                    )
                elif name in b_names:
                    state["b"] = enu_pose_to_ned_odometry(
                        (p.position.x, p.position.y, p.position.z),
                        (p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w),
                    )
                elif len(state["seen_names"]) < 32:
                    state["seen_names"].add(name)

    def _on_clock(msg):
        sim_us = int(msg.sim.sec) * 1_000_000 + int(msg.sim.nsec) // 1000
        with lock:
            if sim_us > state["sim_us"]:
                state["sim_us"] = sim_us

    gz_node = gz_transport.Node()
    gz_node.subscribe(gz_pose_v_pb2.Pose_V, f"/world/{args.world}/dynamic_pose/info", _on_pose_v)
    gz_node.subscribe(gz_pose_v_pb2.Pose_V, f"/world/{args.world}/pose/info", _on_pose_v)
    gz_node.subscribe(gz_clock_pb2.Clock, "/clock", _on_clock)

    rc_feeder = VirtualRCFeeder([(1, args.mavlink_a), (2, args.mavlink_b)])
    rc_feeder.start()

    rclpy.init(args=[])
    ros_node = Node("ab_action_gz_mocap_bridge")
    qos = QoSProfile(
        depth=1,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )
    pub_a = ros_node.create_publisher(VehicleOdometry, args.a_mocap_topic, qos)
    pub_b = ros_node.create_publisher(VehicleOdometry, args.b_mocap_topic, qos)
    pub_a_fcu = ros_node.create_publisher(VehicleOdometry, "/fmu/in/vehicle_visual_odometry", qos)
    pub_b_fcu = ros_node.create_publisher(VehicleOdometry, "/px4_1/fmu/in/vehicle_visual_odometry", qos)

    stop = False

    def _stop(*_):
        nonlocal stop
        stop = True

    signal.signal(signal.SIGTERM, _stop)
    signal.signal(signal.SIGINT, _stop)

    last_log = 0.0
    pub_counts = {"a": 0, "b": 0}
    try:
        while not stop and rclpy.ok():
            with lock:
                a_pose = state["a"]
                b_pose = state["b"]
                sim_us = state["sim_us"]

            if sim_us > 0:
                for key, pose, pub_prev, pub_fcu in (
                    ("a", a_pose, pub_a, pub_a_fcu),
                    ("b", b_pose, pub_b, pub_b_fcu),
                ):
                    if pose is None:
                        continue
                    pos_ned, quat_wxyz = pose
                    msg = VehicleOdometry()
                    msg.timestamp = sim_us
                    msg.timestamp_sample = sim_us
                    msg.pose_frame = VehicleOdometry.POSE_FRAME_NED
                    msg.position = [float(v) for v in pos_ned]
                    msg.q = [float(v) for v in quat_wxyz]
                    msg.velocity_frame = VehicleOdometry.VELOCITY_FRAME_NED
                    msg.velocity = [math.nan, math.nan, math.nan]
                    msg.angular_velocity = [math.nan, math.nan, math.nan]
                    msg.position_variance = [0.01, 0.01, 0.01]
                    msg.orientation_variance = [0.01, 0.01, 0.01]
                    msg.velocity_variance = [math.nan, math.nan, math.nan]
                    pub_prev.publish(msg)
                    pub_fcu.publish(msg)
                    pub_counts[key] += 1

            now = time.monotonic()
            if now - last_log >= 5.0:
                last_log = now
                a_str = f"({a_pose[0][0]:+.2f},{a_pose[0][1]:+.2f},{a_pose[0][2]:+.2f})" if a_pose else "NONE"
                b_str = f"({b_pose[0][0]:+.2f},{b_pose[0][1]:+.2f},{b_pose[0][2]:+.2f})" if b_pose else "NONE"
                print(
                    f"[gz_bridge] sim={sim_us/1e6:.1f}s A_ned={a_str}({pub_counts['a']}) B_ned={b_str}({pub_counts['b']})",
                    flush=True,
                )

            time.sleep(0.01)  # 100 Hz mocap publishing for generous 0.2s freshness margin
    finally:
        rc_feeder.stop()
        ros_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    sub = ap.add_subparsers(dest="cmd", required=True)

    p_prep = sub.add_parser("prepare-receipts")
    p_prep.add_argument("--out-dir", required=True)
    p_prep.add_argument("--a-action-config", required=True)
    p_prep.add_argument("--b-action-config", required=True)
    p_prep.add_argument("--mavlink-a", default="udpin:127.0.0.1:14540")
    p_prep.add_argument("--mavlink-b", default="udpin:127.0.0.1:14541")
    p_prep.add_argument("--expected-cells", type=int, default=4)

    p_run = sub.add_parser("run")
    p_run.add_argument("--world", default="default")
    p_run.add_argument("--a-model", default="x500_0")
    p_run.add_argument("--b-model", default="x500_tray_1,x500_1")
    p_run.add_argument("--a-mocap-topic", default="/payload/mocap/a/odometry_preview")
    p_run.add_argument("--b-mocap-topic", default="/payload/mocap/b/odometry_preview")
    p_run.add_argument("--mavlink-a", default="udpout:127.0.0.1:18570")
    p_run.add_argument("--mavlink-b", default="udpout:127.0.0.1:18571")

    args = ap.parse_args()
    if args.cmd == "prepare-receipts":
        return prepare_receipts(args)
    return run_bridge(args)


if __name__ == "__main__":
    raise SystemExit(main())
