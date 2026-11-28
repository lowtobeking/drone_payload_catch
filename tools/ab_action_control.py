#!/usr/bin/env python3
"""Coordinated operator control for A and B action chains.

Starts A first, monitors A takeoff climb via /a_action/task and mocap, and
triggers B takeoff shortly after A lifts off (without waiting for A to reach
final hover) while enforcing initial horizontal keepout clearance.
"""
import argparse
import json
from pathlib import Path
import sys
import time
import uuid

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from payload_catch.ab_action_sync import (  # noqa: E402
    check_ab_takeoff_clearance,
    is_a_failed_state,
    should_trigger_b_takeoff,
)


def _send_request(node, publisher, get_latest, *, scope, action, confirm, reason):
    latest = get_latest()
    if not latest:
        raise RuntimeError(f"no fresh {scope} supervisor; use independent RC")
    if action == "start" and (latest.get("phase") != "READY" or latest.get("execute") is not True):
        raise RuntimeError(f"{scope} not READY: {latest.get('reason', '')}")
    request = {
        key: latest[key]
        for key in ("scope", "session", "config_digest", "code_digest", "action_digest")
    }
    request.update(
        id=uuid.uuid4().hex,
        stamp=time.time(),
        action=action,
        confirm=confirm,
        reason=reason,
    )
    initial_seq = latest["seq"]
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline:
        if time.time() - request["stamp"] <= 0.45:
            from std_msgs.msg import String

            publisher.publish(String(data=json.dumps(request)))
        import rclpy

        rclpy.spin_once(node, timeout_sec=0.03)
        current = get_latest()
        if not current:
            continue
        accepted = current["seq"] > initial_seq and (
            current["phase"] not in ("READY", "CHECK")
            if action == "start"
            else current["phase"] in ("LAND", "CANCELLED", "MANUAL", "KILL", "DONE", "FAILED")
        )
        if accepted:
            return current
    raise RuntimeError(f"{scope} request '{action}' not confirmed; use RC")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("action", choices=["status", "start", "stop", "kill"])
    ap.add_argument("--confirm", default="")
    ap.add_argument(
        "--trigger-height",
        type=float,
        default=0.40,
        help="A climb height (m) above takeoff origin to trigger B start (default: 0.40)",
    )
    ap.add_argument(
        "--min-xy-gap",
        type=float,
        default=0.80,
        help="Minimum initial horizontal separation (m) between A and B (default: 0.80)",
    )
    ap.add_argument(
        "--wait-a-timeout",
        type=float,
        default=15.0,
        help="Max seconds to wait for A climb trigger before aborting B start (default: 15.0)",
    )
    ap.add_argument(
        "--a-mocap-topic",
        default="/payload/mocap/a/odometry_preview",
    )
    ap.add_argument(
        "--b-mocap-topic",
        default="/payload/mocap/b/odometry_preview",
    )
    ap.add_argument(
        "--skip-mocap-check",
        action="store_true",
        help="Skip initial XY clearance check (not recommended for real flight)",
    )
    args = ap.parse_args()

    expected = {"start": "AB_ACTION_FOLLOW", "kill": "CUT_MOTOR_POWER"}
    if args.action in expected and args.confirm != expected[args.action]:
        ap.error("requires --confirm " + expected[args.action])

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String
    from payload_catch.b_action_node import VehicleOdometry_type
    from payload_catch.b_action_runtime import B_ACTION_SCOPE
    from payload_catch.solo_validation import ACTION_SCOPE as A_ACTION_SCOPE
    from payload_catch.solo_validation_node import bus_qos

    rclpy.init(args=[])
    node = Node("ab_action_operator_" + uuid.uuid4().hex[:8])

    state = {"a": {}, "b": {}, "a_task": {}, "a_pos": None, "b_pos": None, "a_pos_mono": 0.0, "b_pos_mono": 0.0}

    def _on_state(key, expected_scope):
        def _cb(msg):
            data = json.loads(msg.data)
            if data.get("scope") == expected_scope and 0 <= time.time() - data.get("stamp", 0) <= 0.5:
                state[key] = data
        return _cb

    def _on_a_task(msg):
        data = json.loads(msg.data)
        if data.get("scope") == A_ACTION_SCOPE and 0 <= time.time() - data.get("stamp", 0) <= 1.0:
            state["a_task"] = data

    def _on_mocap(key):
        def _cb(msg):
            pos = [float(v) for v in msg.position]
            if len(pos) == 3:
                state[key] = pos
                state[key + "_mono"] = time.monotonic()
        return _cb

    mocap_qos = QoSProfile(
        depth=1,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )
    node.create_subscription(String, "/a_action/state", _on_state("a", A_ACTION_SCOPE), bus_qos())
    node.create_subscription(String, "/b_action/state", _on_state("b", B_ACTION_SCOPE), bus_qos())
    node.create_subscription(String, "/a_action/task", _on_a_task, bus_qos())
    node.create_subscription(VehicleOdometry_type(), args.a_mocap_topic, _on_mocap("a_pos"), mocap_qos)
    node.create_subscription(VehicleOdometry_type(), args.b_mocap_topic, _on_mocap("b_pos"), mocap_qos)

    pub_a = node.create_publisher(String, "/a_action/request", bus_qos())
    pub_b = node.create_publisher(String, "/b_action/request", bus_qos())

    try:
        deadline = time.monotonic() + 4.0
        while (not state["a"] or not state["b"]) and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        if not state["a"] or not state["b"]:
            missing = [k.upper() for k in ("a", "b") if not state[k]]
            raise RuntimeError(f"missing fresh supervisor state for {','.join(missing)}; use RC")

        if args.action == "status":
            print(json.dumps({"a": state["a"], "b": state["b"], "a_task": state["a_task"]}, ensure_ascii=False, indent=2))
            if state["a_pos"] and state["b_pos"]:
                ok, msg = check_ab_takeoff_clearance(state["a_pos"], state["b_pos"], min_xy_gap_m=args.min_xy_gap)
                print(f"mocap_clearance: {ok} ({msg})")
            return 0

        if args.action in ("stop", "kill"):
            confirm = "CUT_MOTOR_POWER" if args.action == "kill" else ""
            errs = []
            for label, pub, key, scope in (
                ("A", pub_a, "a", A_ACTION_SCOPE),
                ("B", pub_b, "b", B_ACTION_SCOPE),
            ):
                try:
                    res = _send_request(
                        node, pub, lambda k=key: state[k],
                        scope=scope, action=args.action, confirm=confirm,
                        reason=f"coordinated operator {args.action}",
                    )
                    print(f"{label} -> {res['phase']}; {res['reason']}")
                except RuntimeError as exc:
                    errs.append(f"{label}: {exc}")
            if errs:
                raise RuntimeError("; ".join(errs))
            return 0

        # action == "start": verify both READY and initial horizontal clearance before launching A
        for label, key in (("A", "a"), ("B", "b")):
            st = state[key]
            if st.get("phase") != "READY" or st.get("execute") is not True:
                raise RuntimeError(f"{label} not READY: {st.get('reason', '')}")

        if not args.skip_mocap_check:
            mocap_deadline = time.monotonic() + 2.0
            while (state["a_pos"] is None or state["b_pos"] is None) and time.monotonic() < mocap_deadline:
                rclpy.spin_once(node, timeout_sec=0.03)
            ok, msg = check_ab_takeoff_clearance(
                state["a_pos"], state["b_pos"], min_xy_gap_m=args.min_xy_gap
            )
            if not ok:
                raise RuntimeError(f"refusing coordinated takeoff: {msg}")
            print(f"initial clearance verified: {msg}")

        res_a = _send_request(
            node, pub_a, lambda: state["a"],
            scope=A_ACTION_SCOPE, action="start", confirm="A_ONLY_EMPTY_ACTION",
            reason="coordinated takeoff A",
        )
        print(f"A started: {res_a['phase']}; {res_a['reason']}")

        wait_deadline = time.monotonic() + args.wait_a_timeout
        while time.monotonic() < wait_deadline:
            rclpy.spin_once(node, timeout_sec=0.02)
            if is_a_failed_state(state["a"]):
                raise RuntimeError(f"A entered {state['a'].get('phase')} before B trigger; B not started")
            a_origin = state["a"].get("origin")
            trigger, reason = should_trigger_b_takeoff(
                state["a_task"], a_origin, state["a_pos"], trigger_height_m=args.trigger_height
            )
            if trigger is None:
                raise RuntimeError(f"aborted waiting for A takeoff ({reason}); B not started")
            if trigger is True:
                print(f"triggering B takeoff: {reason}")
                res_b = _send_request(
                    node, pub_b, lambda: state["b"],
                    scope=B_ACTION_SCOPE, action="start", confirm="B_ONLY_CATCH_ACTION",
                    reason="coordinated follow B",
                )
                print(f"B started: {res_b['phase']}; {res_b['reason']}")
                return 0

        raise RuntimeError(f"timed out after {args.wait_a_timeout:.1f}s waiting for A climb; B not started")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
