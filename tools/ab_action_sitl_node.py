#!/usr/bin/env python3
"""Isolated Gazebo SITL launcher for real ActionNode (A) or BActionNode (B).

Subscribes to Gazebo `/clock` via gz.transport13 and injects pure Gazebo
simulation time (`source_time=clock.now`) into `test_context` inside a
loopback-only isolated network namespace (`test_isolation()`). Combined with
`UXRCE_DDS_SYNCT=0` on the isolated SITL PX4 instances and `defer_sim_delivery=True`
in `AHealth`/`BHealth`, all PX4 DDS timestamps match Gazebo `/clock` exactly
without RTF drift or timesync jumps—even under slow software-rendered GUI mode.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import signal
import sys
import threading
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


class GazeboSimClock:
    """Thread-safe monotonic reader for Gazebo /clock (seconds)."""

    def __init__(self):
        import gz.msgs10.clock_pb2 as gz_clock_pb2
        import gz.transport13 as gz_transport

        self._lock = threading.Lock()
        self._sim_s = 0.0
        self._gz = gz_transport.Node()
        self._gz.subscribe(gz_clock_pb2.Clock, "/clock", self._on_clock)

    def _on_clock(self, msg):
        sec = float(msg.sim.sec) + float(msg.sim.nsec) * 1e-9
        with self._lock:
            if sec > self._sim_s:
                self._sim_s = sec

    def wait_ready(self, timeout_s: float = 20.0) -> float:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            t = self.now()
            if t > 0.0:
                return t
            time.sleep(0.05)
        raise RuntimeError("timed out waiting for Gazebo /clock")

    def now(self) -> float:
        with self._lock:
            return self._sim_s


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("aircraft", choices=("a", "b"))
    ap.add_argument("role", choices=("supervisor", "mission"))
    ap.add_argument("--config", required=True)
    ap.add_argument("--action-config", required=True)
    ap.add_argument("--receipt", required=True)
    ap.add_argument("--identity", required=True)
    ap.add_argument("--log-dir", default="")
    ap.add_argument("--execute", default="true")
    args = ap.parse_args()

    from payload_catch.solo_validation_node import test_isolation

    test_isolation()

    clock = GazeboSimClock()
    t0 = clock.wait_ready(20.0)
    print(f"[sitl_node] {args.aircraft}:{args.role} synced to Gazebo /clock={t0:.2f}s", flush=True)

    identity = json.loads(Path(args.identity).read_text(encoding="utf-8"))
    ros_args = [
        "--ros-args",
        "-p", "config:=" + args.config,
        "-p", "action_config:=" + args.action_config,
        "-p", "receipt:=" + args.receipt,
        "-p", "source_root:=" + str(ROOT),
        "-p", "execute:=" + args.execute,
    ]
    if args.aircraft == "a" and args.log_dir:
        ros_args += ["-p", "log_dir:=" + args.log_dir]

    import rclpy
    from rclpy.signals import SignalHandlerOptions

    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    ctx = {"identity": identity, "source_time": clock.now}
    if args.aircraft == "a":
        from payload_catch.a_action_node import ActionNode

        node = ActionNode(args.role, test_context=ctx)
    else:
        from payload_catch.b_action_node import BActionNode

        node = BActionNode(args.role, test_context=ctx)

    stopping = None

    def _stop(*_):
        nonlocal stopping
        if stopping is None:
            stopping = time.monotonic()
            if args.role == "supervisor":
                node.core.stop("process shutdown requested", stopping)

    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            if stopping is not None and (
                args.role != "supervisor"
                or node.core.phase not in ("LAND", "KILL")
                or time.monotonic() - stopping > 10.0
            ):
                break
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
