"""Independent B-only rendezvous-and-depart action node (SYSID 2, /px4_1/fmu)."""
from collections import deque
import json
import math
from pathlib import Path
import time

import rclpy
from px4_msgs.msg import (
    BatteryStatus,
    EstimatorStatusFlags,
    FailsafeFlags,
    ManualControlSetpoint,
    OffboardControlMode,
    SensorGps,
    TrajectorySetpoint,
    VehicleAttitude,
    VehicleCommand,
    VehicleCommandAck,
    VehicleLandDetected,
    VehicleLocalPosition,
    VehicleStatus,
)
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from .b_action_geometry import load_b_action_geometry
from .b_action_runtime import (
    B_ACTION_SCOPE,
    BActionFlight,
    BActionSupervisor,
    b_action_digest,
    b_code_digest,
    b_hardware_errors,
    b_preflight_errors,
    b_receipt_errors,
    load_b_flight_config,
)
from .preflight_health import HealthAccumulator, MAX_AGE
from .px4_iface import qos_in, qos_out, topic_for
from .safety_runtime import SourceWatch, flight_reasons
from .solo_validation import ACTIVE, read_receipt
from .solo_validation_node import KINDS, OTHER_CONTROL, SoloNode, bus_qos, test_isolation


def _extract_mocap_deque(buf, now, max_age=0.2):
    valid = (
        len(buf) >= 2
        and now - buf[-1][0] <= max_age
        and buf[-1][0] - buf[0][0] >= 0.03
    )
    if not valid:
        return False, [math.nan] * 3, [math.nan] * 3, math.nan
    first, pos, q = buf[0], buf[-1][1], buf[-1][2]
    dt = buf[-1][0] - first[0]
    vel = [(pos[i] - first[1][i]) / dt for i in range(3)]
    w, x, y, z = q
    heading = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return True, pos, vel, heading


class BHealth:
    """Observe B PX4 telemetry (/px4_1/fmu) plus converted planeB and planeA mocap poses."""

    def __init__(self, node, *, b_mocap_topic, a_mocap_topic, source_time=None, defer_sim_delivery=False, require_battery=True):
        self.source_time = source_time or time.time
        self.debug_node = node
        self.require_battery = bool(require_battery)
        self.pending_sim = None
        if defer_sim_delivery:
            test_isolation()
            self.pending_sim = deque(maxlen=256)
        self.acc = HealthAccumulator()
        self.raw = {}
        self.watch = {k: SourceWatch(1.5 if k == "land" else MAX_AGE[k]) for k in KINDS}
        self.subscriptions = [
            node.create_subscription(
                cls,
                topic_for(1, "out/" + suffix),
                lambda m, k=k: self.receive(k, m),
                qos_in(),
            )
            for k, (cls, suffix) in KINDS.items()
        ]
        self.b_mocap = deque(maxlen=12)
        self.a_mocap = deque(maxlen=12)
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.b_mocap_sub = node.create_subscription(
            VehicleOdometry_type(), b_mocap_topic, lambda m: self._receive_mocap(self.b_mocap, m), qos
        )
        self.a_mocap_sub = node.create_subscription(
            VehicleOdometry_type(), a_mocap_topic, lambda m: self._receive_mocap(self.a_mocap, m), qos
        )

    def _receive_mocap(self, buf, msg):
        pos, q = [float(v) for v in msg.position], [float(v) for v in msg.q]
        if (
            len(pos) != 3
            or len(q) != 4
            or not all(math.isfinite(v) for v in pos + q)
            or abs(sum(v * v for v in q) - 1.0) > 0.05
        ):
            return
        buf.append((time.monotonic(), pos, q))

    def receive(self, key, msg, *, queued=False):
        wall, mono = self.source_time(), time.monotonic()
        if (
            not queued
            and self.pending_sim is not None
            and 0 < msg.timestamp / 1e6 - wall <= 0.1
        ):
            self.pending_sim.append((mono, key, msg))
            return
        accepted = self.watch[key].accept(msg.timestamp / 1e6, (), wall, mono)
        if accepted:
            self.raw[key] = msg
            if key in self.acc.samples:
                self.acc.record(key, msg, mono)
        elif not self.watch[key].valid and key in self.acc.samples:
            if self.pending_sim is not None:
                self.debug_node.get_logger().warning(
                    f"SIM_B_SOURCE_REJECT {key} stamp={msg.timestamp/1e6:.6f} now={wall:.6f} queued={queued}"
                )
            from types import SimpleNamespace
            self.acc.record(key, SimpleNamespace(timestamp=0), mono)

    def observe(self):
        wall, mono = self.source_time(), time.monotonic()
        if self.pending_sim is not None:
            waiting = list(self.pending_sim)
            self.pending_sim.clear()
            for at, key, msg in waiting:
                if msg.timestamp / 1e6 <= wall or mono - at >= 0.1:
                    self.receive(key, msg, queued=True)
                else:
                    self.pending_sim.append((at, key, msg))
            wall, mono = self.source_time(), time.monotonic()
        fresh = {k: w.fresh(wall, mono) for k, w in self.watch.items()}
        status, land = self.raw.get("status"), self.raw.get("land")
        p, att, batt = self.raw.get("lpos"), self.raw.get("att"), self.raw.get("batt")
        get = lambda obj, key, default: getattr(obj, key, default)
        q = list(get(att, "q", [math.nan] * 4))
        tilt = math.inf
        if len(q) == 4 and all(math.isfinite(v) for v in q):
            tilt = math.degrees(math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (q[1] ** 2 + q[2] ** 2)))))
        snapshot = self.acc.snapshot(mono)
        px4_pos = [get(p, k, math.nan) for k in ("x", "y", "z")]
        px4_vel = [get(p, k, math.nan) for k in ("vx", "vy", "vz")]

        b_ok, b_pos, b_vel, b_heading = _extract_mocap_deque(self.b_mocap, mono, max_age=0.2)
        a_ok, a_pos, _, _ = _extract_mocap_deque(self.a_mocap, mono, max_age=0.5)

        source_keys = ("status", "lpos", "att", "failsafe", "est", "rc", "land") + (
            ("batt",) if self.require_battery else ()
        )
        telemetry = dict(
            status_fresh=fresh["status"],
            land_fresh=fresh["land"],
            identity_ok=fresh["status"] and get(status, "system_id", -1) == 2 and get(status, "component_id", -1) == 1,
            source_ok=all(fresh[k] for k in source_keys),
            armed=get(status, "arming_state", -1) == 2,
            nav=get(status, "nav_state", -1),
            landed=get(land, "landed", False),
            px4_position=px4_pos,
            px4_velocity=px4_vel,
            position=b_pos,
            velocity=b_vel,
            a_position=a_pos,
            b_mocap_ok=b_ok,
            a_mocap_ok=a_ok,
            mocap_ok=b_ok and a_ok,
            heading=b_heading if b_ok else get(p, "heading", math.nan),
            tilt=tilt,
            reset_counters=[
                get(p, k, -1)
                for k in (
                    "xy_reset_counter",
                    "z_reset_counter",
                    "vxy_reset_counter",
                    "vz_reset_counter",
                    "heading_reset_counter",
                )
            ],
            cells=get(batt, "cell_count", -1),
            voltage=get(batt, "voltage_v", math.nan),
        )
        if not math.isfinite(telemetry["heading"]) or -1 in telemetry["reset_counters"]:
            telemetry["source_ok"] = False
        return snapshot, telemetry


def VehicleOdometry_type():
    from px4_msgs.msg import VehicleOdometry
    return VehicleOdometry


class BActionNode(SoloNode):
    scope = B_ACTION_SCOPE
    topic = "/b_action/"
    control = dict(
        vehicle_command="b_action_supervisor",
        offboard_control_mode="b_action_mission",
        trajectory_setpoint="b_action_mission",
    )
    node_prefix = "b_action_"
    host_role = "b"
    start_confirm = "B_ONLY_CATCH_ACTION"
    log_prefix = "B_ACTION "

    def __init__(self, role, *, test_context=None):
        super().__init__(role, test_context=test_context)
        # Rebind PX4 publishers/subscribers from /fmu/... (SoloNode default) to /px4_1/fmu/...
        if role == "supervisor":
            self.destroy_publisher(self.command_pub)
            self.command_pub = self.create_publisher(
                VehicleCommand, topic_for(1, "in/vehicle_command"), qos_out()
            )
            self.create_subscription(
                VehicleCommandAck, topic_for(1, "out/vehicle_command_ack"), self.receive_ack, qos_in()
            )
        else:
            self.destroy_publisher(self.mode_pub)
            self.destroy_publisher(self.trajectory_pub)
            self.mode_pub = self.create_publisher(
                OffboardControlMode, topic_for(1, "in/offboard_control_mode"), qos_out()
            )
            self.trajectory_pub = self.create_publisher(
                TrajectorySetpoint, topic_for(1, "in/trajectory_setpoint"), qos_out()
            )

    def load_flight_config(self, path):
        return load_b_flight_config(path)

    def configure_extra(self, param):
        self.cfg = load_b_flight_config(param("config"))
        self.declare_parameter("action_config", "")
        self.geometry_path = self.get_parameter("action_config").value
        self.geometry = load_b_action_geometry(self.geometry_path)
        self.geometry_digest = b_action_digest(self.geometry_path)

    def code_fingerprint(self):
        return b_code_digest(self.root)

    def make_health(self, *, defer_sim_delivery=False):
        return BHealth(
            self,
            b_mocap_topic=self.geometry.b_mocap_topic,
            a_mocap_topic=self.geometry.a_mocap_topic,
            source_time=self.source_time,
            defer_sim_delivery=defer_sim_delivery,
            require_battery=self.cfg.require_battery,
        )

    def make_core(self, role):
        return (
            BActionSupervisor(self.cfg, self.geometry, execute=self.execute)
            if role == "supervisor"
            else BActionFlight(self.geometry)
        )

    def message_tags(self):
        return {"action_digest": self.geometry_digest}

    def envelope_ok(self, data):
        return super().envelope_ok(data) and data.get("action_digest") == self.geometry_digest

    def static_errors(self, wall):
        return (
            self.cfg.site_errors(self.identity)
            + self.runtime_errors
            + self.graph_errors
            + b_receipt_errors(
                read_receipt(self.receipt_path),
                self.cfg,
                self.identity,
                self.fingerprint,
                wall,
                action_digest=self.geometry_digest,
            )
        )

    def graph_check(self):
        errors = []
        for suffix, owner in self.control.items():
            infos = self.get_publishers_info_by_topic(topic_for(1, "in/" + suffix))
            if len(infos) != 1 or infos[0].node_name != owner or infos[0].node_namespace != "/":
                errors.append("missing/foreign/duplicate control publisher: " + suffix)
        for suffix in OTHER_CONTROL:
            if self.get_publishers_info_by_topic(topic_for(1, "in/" + suffix)):
                errors.append("competing control publisher: " + suffix)
        self.graph_errors = errors

    def send_command(self, ticket, now):
        msg = VehicleCommand()
        msg.timestamp = int(self.source_time() * 1e6)
        msg.command = ticket.command
        msg.target_system, msg.target_component = 2, 1
        msg.source_system, msg.source_component = 255, 191
        msg.from_external = True
        if ticket.action == "offboard":
            msg.param1, msg.param2 = 1.0, 6.0
        elif ticket.action in ("arm", "kill"):
            msg.param1 = 1.0
        self.command_pub.publish(msg)
        ticket.sent(now)

    def send_b_setpoint(self, velocity, px4_target, yaw):
        phase = self.core.last_phase
        stamp = int(self.source_time() * 1e6)
        mode = OffboardControlMode()
        mode.timestamp = stamp
        target = TrajectorySetpoint()
        target.timestamp = stamp

        if phase in ("ALIGN_SETTLE", "DEPART_SETTLE") and px4_target is not None:
            mode.position, mode.velocity = True, True
            target.position = [float(v) for v in px4_target]
            target.velocity = [0.0, 0.0, 0.0]
        elif phase == "TAKEOFF" and px4_target is not None:
            mode.position, mode.velocity = True, True
            target.position = [float(px4_target[0]), float(px4_target[1]), math.nan]
            target.velocity = [math.nan, math.nan, float(velocity[2])]
        else:
            mode.velocity = True
            target.position = [math.nan, math.nan, math.nan]
            target.velocity = [float(v) for v in velocity]

        target.acceleration = [math.nan] * 3
        target.jerk = [math.nan] * 3
        target.yaw, target.yawspeed = float(yaw), math.nan
        self.trajectory_pub.publish(target)
        self.mode_pub.publish(mode)

    def tick(self):
        if self.role == "supervisor":
            now, wall = time.monotonic(), self.wall_time()
            peer_fresh = self.peer_watch.fresh(wall, now)
            if (
                self.core.phase == "FLY"
                and peer_fresh
                and self.peer.get("phase") in ("DEPART_TRANSLATE", "DEPART_SETTLE", "LAND_REQUESTED")
            ):
                # Override observe() output for supervisor FLY once catch_anchor is latched.
                orig_observe = self.health.observe
                def _observe_depart():
                    snap, tel = orig_observe()
                    tel["require_a_mocap"] = False
                    return snap, tel
                self.health.observe = _observe_depart
                try:
                    return super().tick()
                finally:
                    self.health.observe = orig_observe
            return super().tick()
        now, wall = time.monotonic(), self.wall_time()
        if now - self.last_graph > 0.25:
            self.graph_check()
            self.last_graph = now
        snapshot, telemetry = self.health.observe()
        peer_fresh = self.peer_watch.fresh(wall, now)
        phase = self.peer.get("phase", "CHECK") if peer_fresh else "STALE"
        require_a = self.core.last_phase not in ("DEPART_TRANSLATE", "DEPART_SETTLE", "LAND_REQUESTED")
        health_errors = (
            flight_reasons(snapshot, require_rc=True, require_battery=self.cfg.require_battery)
            + b_hardware_errors(telemetry, self.cfg, require_a_mocap=require_a)
            + self.graph_errors
        )
        healthy = not health_errors
        streamed = False
        if self.execute and peer_fresh and self.peer.get("permit") is True and phase in ACTIVE:
            errors = list(health_errors)
            if phase in ("ARM", "FLY") and telemetry["status_fresh"] and telemetry["nav"] != 14:
                errors.append("PX4/RC mode takeover")
            if phase != "FLY":
                errors += self.static_errors(wall)
                errors += b_preflight_errors(
                    snapshot,
                    telemetry,
                    self.cfg,
                    ground=phase != "ARM",
                    checks=not (phase == "ARM" and telemetry["armed"]),
                )
            if errors:
                self.core.stop_latched = True
                self.request("land", "; ".join(errors))
            else:
                velocity, px4_target, land = self.core.step(
                    now,
                    phase,
                    self.peer["origin"],
                    telemetry["position"],
                    telemetry["velocity"],
                    telemetry["a_position"],
                    telemetry["px4_position"],
                )
                if land:
                    self.request("land", self.core.last_phase)
                elif velocity is not None:
                    self.send_b_setpoint(velocity, px4_target, self.peer["yaw"])
                    streamed = True
        elif self.execute and not peer_fresh and self.core.last_phase in (
            "PRESTREAM",
            "TAKEOFF",
            "APPROACH",
            "ALIGN_SETTLE",
            "DEPART_TRANSLATE",
            "DEPART_SETTLE",
        ):
            self.core.stop_latched = True
            self.request("land", "supervisor state lease expired")

        self.counter += 1
        data = dict(
            scope=self.scope,
            config_digest=self.cfg.digest,
            code_digest=self.fingerprint,
            **self.message_tags(),
            session=self.peer_session,
            seq=self.counter,
            stamp=wall,
            healthy=healthy and not self.core.stop_latched,
            streamed=streamed,
            phase=self.core.last_phase,
            health_errors=health_errors,
            release_allowed=False,
        )
        self.state_pub.publish(String(data=json.dumps(data, allow_nan=False)))
        if phase != self.last_phase:
            self.get_logger().info(self.log_prefix + phase)
            self.last_phase = phase


def main():
    import argparse
    import signal

    parser = argparse.ArgumentParser()
    parser.add_argument("role", choices=("supervisor", "mission"))
    args, ros_args = parser.parse_known_args()
    from rclpy.signals import SignalHandlerOptions

    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    node = BActionNode(args.role)
    stopping = None

    def stop(*_):
        nonlocal stopping
        if stopping is None:
            stopping = time.monotonic()
            if args.role == "supervisor":
                node.core.stop("process shutdown requested", stopping)

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            if stopping is not None and (
                args.role != "supervisor"
                or node.core.phase not in ("LAND", "KILL")
                or time.monotonic() - stopping > 32
            ):
                break
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
