#!/usr/bin/env python3
"""Real B-only nodes against a FAKE PX4 (SYSID 2) in an isolated, loopback-only netns."""
from dataclasses import asdict
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


def component():
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from payload_catch.solo_validation_node import test_isolation
    from payload_catch.b_action_node import BActionNode

    test_isolation()
    role, cfg, action_cfg, receipt, mode, identity = sys.argv[2:]
    args = [
        "--ros-args",
        "--log-level",
        "warn",
        "-p",
        "config:=" + cfg,
        "-p",
        "action_config:=" + action_cfg,
        "-p",
        "receipt:=" + receipt,
        "-p",
        "source_root:=" + str(ROOT),
        "-p",
        "execute:=" + mode,
    ]
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = BActionNode(role, test_context={"identity": json.loads(identity)})
    stop = False

    def stopping(*_):
        nonlocal stop
        stop = True

    signal.signal(signal.SIGTERM, stopping)
    try:
        deadline = time.monotonic() + 65
        while not stop and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.02)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def case(name, report):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String
    from px4_msgs.msg import (
        OffboardControlMode,
        TrajectorySetpoint,
        VehicleCommand,
        VehicleCommandAck,
        VehicleOdometry,
    )
    from payload_catch.b_action_geometry import load_b_action_geometry
    from payload_catch.b_action_runtime import (
        B_ACTION_SCOPE as SCOPE,
        BActionFlightConfig,
        b_action_digest,
        b_code_digest,
    )
    from payload_catch.px4_iface import qos_in, topic_for
    from payload_catch.solo_validation_node import KINDS, bus_qos
    from tools.test_a_solo import packet, receipt as fake_receipt

    TOPIC = "/b_action/"
    monitor = QoSProfile(
        depth=30,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )
    telemetry_qos = qos_in()
    cfg = BActionFlightConfig(
        hostname="FAKE_B",
        board_serial="FAKE_B_BOARD_" + name,
        site_checked=True,
        payload_removed=True,
        positioning="external_local",
        height_m=0.4,
        hover_s=2.0,
        climb_speed=0.3,
        xy_speed=0.3,
        radius_m=6.0,
        max_height_m=2.0,
        takeoff_timeout_s=25.0,
        max_flight_s=110.0,
    )
    identity = dict(hostname=cfg.hostname, board_serial=cfg.board_serial, boot_id="NETNS_FAKE_BOOT")
    workers, handles = [], []
    result = dict(
        case=name,
        mock_only=True,
        real_px4=False,
        commands=[],
        phases=[],
        setpoints=0,
        offboard_modes=0,
    )
    latest = {}
    armed, nav = False, 0
    origin = [-0.5, 1.0, -0.05]
    a_pos = [0.7, 0.2, -1.0]
    px4_offset = [3.0, -2.0, 0.1]  # deliberate PX4 local origin shift vs mocap
    pos, vel = list(origin), [0.0, 0.0, 0.0]
    target_position, target_velocity = None, [0.0, 0.0, 0.0]

    def receive_command(msg):
        nonlocal armed, nav
        assert (msg.target_system, msg.target_component, msg.source_system, msg.source_component) == (
            2,
            1,
            255,
            191,
        )
        assert msg.command in (176, 400, 21, 185)
        result["commands"].append(msg.command)
        if msg.command == 176:
            assert msg.param1 == 1 and msg.param2 == 6
            nav = 14
        elif msg.command == 400:
            assert nav == 14 and msg.param1 == 1
            armed = True
        elif msg.command == 21:
            nav = 18
        elif msg.command == 185:
            armed, nav = False, 13
        ack = VehicleCommandAck()
        ack.timestamp, ack.command, ack.result = int(time.time() * 1e6), msg.command, 0
        ack.target_system, ack.target_component = 255, 191
        ackpub.publish(ack)

    def receive_setpoint(msg):
        nonlocal target_position, target_velocity
        position = [float(x) for x in msg.position]
        target_velocity = [float(x) for x in msg.velocity]
        if all(math.isfinite(x) for x in position):
            target_position = [position[i] - px4_offset[i] for i in range(3)]
        elif all(math.isfinite(x) for x in position[:2]):
            target_position = [position[0] - px4_offset[0], position[1] - px4_offset[1], math.nan]
        else:
            target_position = None
        result["setpoints"] += 1

    def receive_mode(msg):
        assert msg.velocity and not msg.attitude and not msg.body_rate
        result["offboard_modes"] += 1

    def state(msg):
        nonlocal latest
        data = json.loads(msg.data)
        if data.get("config_digest") != cfg.digest:
            return
        latest = data
        assert data["release_allowed"] is False
        if not result["phases"] or result["phases"][-1] != data["phase"]:
            result["phases"].append(data["phase"])
            print(name, data["phase"], data["reason"], flush=True)

    def request(action, **extra):
        data = {k: latest[k] for k in ("scope", "session", "config_digest", "code_digest", "action_digest")}
        import uuid

        data.update(id=uuid.uuid4().hex, stamp=time.time(), action=action, **extra)
        requestpub.publish(String(data=json.dumps(data)))

    rclpy.init(args=[])
    node = Node("b_solo_fake_px4_" + name)
    pubs = {
        key: node.create_publisher(cls, topic_for(1, "out/" + suffix), telemetry_qos)
        for key, (cls, suffix) in KINDS.items()
    }
    ackpub = node.create_publisher(
        VehicleCommandAck, topic_for(1, "out/vehicle_command_ack"), telemetry_qos
    )
    requestpub = node.create_publisher(String, TOPIC + "request", bus_qos())
    b_mocap_pub = node.create_publisher(VehicleOdometry, "/payload/mocap/b/odometry_preview", monitor)
    a_mocap_pub = node.create_publisher(VehicleOdometry, "/payload/mocap/a/odometry_preview", monitor)
    node.create_subscription(VehicleCommand, topic_for(1, "in/vehicle_command"), receive_command, monitor)
    node.create_subscription(
        TrajectorySetpoint, topic_for(1, "in/trajectory_setpoint"), receive_setpoint, monitor
    )
    node.create_subscription(
        OffboardControlMode, topic_for(1, "in/offboard_control_mode"), receive_mode, monitor
    )
    node.create_subscription(String, TOPIC + "state", state, bus_qos())
    foreign = (
        node.create_publisher(VehicleCommand, topic_for(1, "in/vehicle_command"), monitor)
        if name == "conflict"
        else None
    )
    try:
        with tempfile.TemporaryDirectory(prefix="b-action-", dir=report) as temp:
            cfgpath, actionpath, receiptpath = (
                Path(temp) / "config.yaml",
                Path(temp) / "action.yaml",
                Path(temp) / "receipt.json",
            )
            import yaml

            cfgpath.write_text(yaml.safe_dump(asdict(cfg)), encoding="utf-8")
            actionpath.write_bytes((ROOT / "config/b_action_solo.yaml").read_bytes())
            load_b_action_geometry(actionpath)
            d = fake_receipt(cfg)
            d.update(
                schema=SCOPE,
                scope=SCOPE,
                drone_ids=[1],
                system_id=2,
                params_checked=[1],
                action_digest=b_action_digest(actionpath),
                identity=identity,
                checked_at=time.time(),
                code_digest=b_code_digest(ROOT),
            )
            receiptpath.write_text(json.dumps(d), encoding="utf-8")
            for role in ("supervisor", "mission"):
                log = (report / (name + "_" + role + ".log")).open("w", encoding="utf-8")
                handles.append(log)
                process = subprocess.Popen(
                    [
                        sys.executable,
                        str(Path(__file__).resolve()),
                        "--component",
                        role,
                        str(cfgpath),
                        str(actionpath),
                        str(receiptpath),
                        "false" if name == "check_only" else "true",
                        json.dumps(identity),
                    ],
                    cwd=ROOT,
                    stdout=log,
                    stderr=subprocess.STDOUT,
                )
                workers.append(process)
            result["worker_pids"] = [p.pid for p in workers]
            started = False
            injected = False
            last_telemetry = 0.0
            t0 = previous = time.monotonic()
            while time.monotonic() - t0 < 55:
                now = time.monotonic()
                dt = min(0.05, now - previous)
                previous = now
                if any(p.poll() is not None for p in workers) and not (name == "task_loss" and injected):
                    raise RuntimeError("B component exited; inspect logs")
                if armed and nav == 14:
                    vel = [v if math.isfinite(v) else 0.0 for v in target_velocity]
                    if target_position is not None:
                        for k in range(3):
                            if math.isfinite(target_position[k]):
                                limit = cfg.xy_speed if k < 2 else cfg.climb_speed
                                vel[k] = max(-limit, min(limit, target_position[k] - pos[k]))
                    for k in range(3):
                        pos[k] += vel[k] * dt
                elif armed and nav == 18:
                    vel = [0.0, 0.0, 0.4]
                    pos[2] += vel[2] * dt
                    if pos[2] >= origin[2]:
                        pos[2], armed = origin[2], False
                        vel = [0.0, 0.0, 0.0]
                if now - last_telemetry >= 0.05:
                    last_telemetry = now
                    ts = int(time.time() * 1e6)
                    b_mocap = VehicleOdometry()
                    b_mocap.timestamp = ts
                    b_mocap.position = list(pos)
                    b_mocap.q = [1.0, 0.0, 0.0, 0.0]
                    b_mocap_pub.publish(b_mocap)
                    if name != "missing_a":
                        a_mocap = VehicleOdometry()
                        a_mocap.timestamp = ts
                        a_mocap.position = list(a_pos)
                        a_mocap.q = [1.0, 0.0, 0.0, 0.0]
                        a_mocap_pub.publish(a_mocap)
                    for key, (cls, _) in KINDS.items():
                        msg = cls()
                        msg.timestamp = ts
                        if key == "land":
                            msg.landed = not armed or pos[2] > -0.02
                        else:
                            fixture = packet(key, msg.timestamp)
                            for attr, value in vars(fixture).items():
                                if hasattr(msg, attr):
                                    setattr(msg, attr, value)
                            if key == "status":
                                msg.system_id, msg.component_id = 2, 1
                                msg.arming_state, msg.nav_state = (2 if armed else 1), nav
                                msg.pre_flight_checks_pass = not armed
                            elif key == "lpos":
                                msg.x, msg.y, msg.z = [pos[i] + px4_offset[i] for i in range(3)]
                                msg.vx, msg.vy, msg.vz = vel
                                msg.heading = 0.0
                            elif key == "batt":
                                msg.voltage_v, msg.cell_count = 16.2, 4
                                msg.remaining = 0.39 if name == "low_battery" else 0.8
                        pubs[key].publish(msg)
                rclpy.spin_once(node, timeout_sec=0.005)
                if latest.get("phase") == "READY" and not started:
                    request("start", confirm="B_ONLY_CATCH_ACTION")
                    started = True
                if latest.get("phase") == "FLY" and not injected:
                    if name == "operator_stop":
                        request("stop", reason="mock operator stop")
                    elif name == "task_loss":
                        workers[1].terminate()
                    elif name == "manual":
                        nav = 3
                    injected = True
                phase = latest.get("phase")
                if name in ("normal", "operator_stop", "task_loss") and phase == "DONE":
                    break
                if name == "manual" and phase == "MANUAL":
                    count = len(result["commands"])
                    until = time.monotonic() + 0.6
                    while time.monotonic() < until:
                        rclpy.spin_once(node, timeout_sec=0.02)
                    assert len(result["commands"]) == count
                    break
                if name in ("missing_a", "low_battery", "conflict", "check_only") and now - t0 > 6:
                    assert not result["commands"] and not result["setpoints"] and not result["offboard_modes"]
                    break
            else:
                raise AssertionError("B-only test timed out in " + str(latest))
            if name == "normal":
                assert latest["phase"] == "DONE" and not armed
                assert abs(pos[0] - (a_pos[0] - 1.0)) < 0.2
                assert abs(pos[1] - a_pos[1]) < 0.2
            result.update(passed=True, final_phase=latest.get("phase"), landed=not armed, final_position=pos)
    finally:
        for process in workers:
            if process.poll() is None:
                process.terminate()
        for process in workers:
            try:
                process.wait(timeout=6)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=5)
        for handle in handles:
            handle.close()
        result["workers_stopped"] = all(p.poll() is not None for p in workers)
        node.destroy_node()
        rclpy.shutdown()
        (report / (name + ".json")).write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    return result


def main():
    from payload_catch.solo_validation_node import test_isolation

    test_isolation()
    report = ROOT / "report/b_action_ros"
    report.mkdir(parents=True, exist_ok=True)
    results = []
    cases = (
        sys.argv[2:]
        if len(sys.argv) > 1 and sys.argv[1] == "--cases"
        else ("missing_a", "low_battery", "conflict", "check_only", "normal", "operator_stop", "task_loss", "manual")
    )
    for name in cases:
        results.append(case(name, report))
    (report / "ros_summary.json").write_text(json.dumps(results, indent=2) + "\n", encoding="utf-8")
    print("B_ACTION_ROS", len(results), "cases passed; all workers stopped", flush=True)


if __name__ == "__main__":
    component() if len(sys.argv) > 1 and sys.argv[1] == "--component" else main()
