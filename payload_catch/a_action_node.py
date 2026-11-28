"""Independent A-only empty-claw action using the solo flight supervisor."""
from collections import deque
import json
import math
import os
from pathlib import Path
import time

import rclpy
from px4_msgs.msg import VehicleOdometry, OffboardControlMode, TrajectorySetpoint
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import String
from .a_action_geometry import load_action_geometry
from .a_action_runtime import ActionFlight, ActionSupervisor, action_digest
from .safety_runtime import flight_reasons
from .servo_pwm import MockPWM, PWMWorker
from .solo_validation import (ACTION_SCOPE, ACTIVE, code_digest, hardware_errors,
                              preflight_errors, read_receipt, receipt_errors)
from .solo_validation_node import AHealth, SoloNode, bus_qos, check_runtime, local_identity


class ActionHealth(AHealth):
    """Use the bridge's validated planeA pose for mission geometry."""

    def __init__(self, node, *, source_time=None, defer_sim_delivery=False):
        super().__init__(node, source_time=source_time,
                         defer_sim_delivery=defer_sim_delivery)
        self.mocap = deque(maxlen=12)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        self.mocap_sub = node.create_subscription(
            VehicleOdometry, "/payload/mocap/a/odometry_preview",
            self.receive_mocap, qos)

    def receive_mocap(self, msg):
        position, q = [float(v) for v in msg.position], [float(v) for v in msg.q]
        if (len(position) != 3 or len(q) != 4
                or not all(math.isfinite(v) for v in position + q)
                or abs(sum(v*v for v in q) - 1.) > .05):
            return
        now = time.monotonic()
        self.mocap.append((now, position, q))

    def observe(self):
        snapshot, telemetry = super().observe()
        telemetry["px4_position"] = list(telemetry["position"])
        now = time.monotonic()
        valid = (len(self.mocap) >= 2 and now - self.mocap[-1][0] <= .2
                 and self.mocap[-1][0] - self.mocap[0][0] >= .03)
        telemetry["mocap_ok"] = valid
        if not valid:
            telemetry["position"] = [math.nan] * 3
            telemetry["velocity"] = [math.nan] * 3
            return snapshot, telemetry
        first, position, q = self.mocap[0], self.mocap[-1][1], self.mocap[-1][2]
        dt = self.mocap[-1][0] - first[0]
        telemetry["position"] = position
        telemetry["velocity"] = [(position[i] - first[1][i]) / dt for i in range(3)]
        w, x, y, z = q
        telemetry["heading"] = math.atan2(2 * (w*z + x*y),
                                          1 - 2 * (y*y + z*z))
        return snapshot, telemetry


def trace_value(value):
    if isinstance(value, dict):
        return {key: trace_value(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [trace_value(item) for item in value]
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


class ActionNode(SoloNode):
    scope = ACTION_SCOPE
    topic = "/a_action/"
    control = dict(vehicle_command="a_action_supervisor",
                   offboard_control_mode="a_action_mission",
                   trajectory_setpoint="a_action_mission")
    node_prefix = "a_action_"
    start_confirm = "A_ONLY_EMPTY_ACTION"
    log_prefix = "A_ACTION "

    def receive_b_task(self, msg):
        try:
            data = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        if (not isinstance(data, dict)
                or data.get("scope") != "b_action_solo_v1"
                or type(data.get("stamp")) not in (int, float)
                or not 0 <= self.wall_time() - data["stamp"] <= 1.0):
            return
        self.b_task = (time.monotonic(), data)

    def b_task_status(self, now):
        if self.b_task is None or now - self.b_task[0] > 1.0:
            return False, False
        data = self.b_task[1]
        b_phase = data.get("phase")
        b_healthy = data.get("healthy") is True
        return (
            b_healthy and b_phase == "ALIGN_SETTLE",
            b_phase in ("DEPART_TRANSLATE", "DEPART_SETTLE", "LAND_REQUESTED"),
        )

    def configure_extra(self, param):
        self.declare_parameter("action_config", "")
        self.geometry_path = self.get_parameter("action_config").value
        self.geometry = load_action_geometry(self.geometry_path)
        self.geometry_digest = action_digest(self.geometry_path)
        self.b_task = None
        if self.role == "mission" and self.geometry.wait_for_b:
            self.create_subscription(String, "/b_action/task", self.receive_b_task, bus_qos())
        if (self.cfg.height_m != self.geometry.height_above_takeoff_m
                or self.cfg.xy_speed < self.geometry.max_horizontal_speed_m_s
                or self.cfg.climb_speed < self.geometry.max_vertical_speed_m_s
                or self.cfg.radius_m < math.hypot(
                    self.geometry.travel_mocap_x_m,
                    self.geometry.return_mocap_y_m)
                                  + self.geometry.waypoint_xy_tolerance_m):
            raise ValueError("A action flight config does not cover approved geometry")

    def code_fingerprint(self):
        return code_digest(self.root, action=True)

    def make_health(self, *, defer_sim_delivery=False):
        return ActionHealth(self, source_time=self.source_time,
                            defer_sim_delivery=defer_sim_delivery)

    def make_core(self, role):
        return (ActionSupervisor(self.cfg, self.geometry, execute=self.execute)
                if role == "supervisor" else ActionFlight(self.geometry))

    def message_tags(self):
        return {"action_digest": self.geometry_digest}

    def __init__(self, role, *, test_context=None):
        super().__init__(role, test_context=test_context)
        self.pwm = None
        self.pwm_started = None
        self.pwm_result = None
        self.pwm_receipt = None
        self.last_open_request = -math.inf
        self.declare_parameter("log_dir", "")
        self.trace = None
        log_dir = self.get_parameter("log_dir").value
        if self.execute and not log_dir:
            self.runtime_errors.append("A action log_dir required")
        elif log_dir:
            self.trace = (Path(log_dir) / ("a_action_" + role + "_" + self.session + ".jsonl")).open(
                "x", encoding="utf-8", buffering=1)
        if role == "supervisor" and self.execute:
            if test_context is not None:
                self.pwm = MockPWM()
            elif (os.geteuid() != 0 or
                  not self.root.as_posix().startswith("/opt/payload_catch/") or
                  self.root.stat().st_uid != 0 or self.root.stat().st_mode & 0o022):
                self.runtime_errors.append("A action requires protected root runtime")
            else:
                try:
                    self.pwm = PWMWorker(20_000_000, max_output_s=2.0)
                except (RuntimeError, OSError) as exc:
                    self.runtime_errors.append("PWM prepare failed: " + str(exc))
        if test_context is None:
            for name in ("a_action_node", "a_action_runtime", "a_action_mission",
                         "a_action_geometry", "servo_pwm"):
                module = __import__("payload_catch." + name, fromlist=[""])
                if Path(module.__file__).read_bytes() != (
                        self.root / "payload_catch" / (name + ".py")).read_bytes():
                    self.runtime_errors.append("installed/source code mismatch: " + name)

    def envelope_ok(self, data):
        return (super().envelope_ok(data)
                and data.get("action_digest") == self.geometry_digest)

    def static_errors(self, wall):
        return (self.cfg.site_errors(self.identity) + self.runtime_errors
                + self.graph_errors
                + receipt_errors(read_receipt(self.receipt_path), self.cfg,
                                 self.identity, self.fingerprint, wall,
                                 scope=ACTION_SCOPE,
                                 action_digest=self.geometry_digest))

    def send_setpoint(self, velocity, yaw):
        phase = self.core.last_phase
        if phase not in ("PRESTREAM", "TAKEOFF", "SETTLE", "WAIT_B_ALIGN",
                         "PWM_ACTION", "WAIT_B_DEPART",
                         "RETURN_TRANSLATE", "RETURN_SETTLE"):
            return super().send_setpoint(velocity, yaw)
        anchor = self.peer.get("px4_origin")
        if (not isinstance(anchor, list) or len(anchor) != 3
                or any(type(value) not in (int, float) or not math.isfinite(value)
                       for value in anchor)):
            self.core.stop_latched = True
            self.request("land", "PX4 position anchor missing or invalid")
            return
        stamp = int(self.source_time() * 1e6)
        mode = OffboardControlMode()
        mode.timestamp, mode.position, mode.velocity = stamp, True, True
        target = TrajectorySetpoint()
        target.timestamp = stamp
        if phase in ("SETTLE", "WAIT_B_ALIGN", "PWM_ACTION", "WAIT_B_DEPART"):
            target.position = [float(value) for value in self.geometry.target_ned_m(anchor)]
            target.velocity = [0., 0., 0.]
        elif phase == "RETURN_SETTLE":
            target.position = [float(value) for value in self.geometry.post_pwm_target_ned_m(anchor)]
            target.velocity = [0., 0., 0.]
        elif phase == "RETURN_TRANSLATE":
            target.position = [math.nan, math.nan,
                               float(self.geometry.post_pwm_target_ned_m(anchor)[2])]
            target.velocity = [float(velocity[0]), float(velocity[1]), 0.]
        else:
            target.position = [float(anchor[0]), float(anchor[1]), math.nan]
            target.velocity = [math.nan, math.nan, float(velocity[2])]
        target.acceleration = [math.nan] * 3
        target.jerk = [math.nan] * 3
        target.yaw, target.yawspeed = float(yaw), math.nan
        self.trajectory_pub.publish(target)
        self.mode_pub.publish(mode)

    def receive_request(self, msg):
        try:
            data = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        if not isinstance(data, dict):
            return
        if data.get("action") != "open":
            return super().receive_request(msg)
        if (self.role != "supervisor" or not self.envelope_ok(data)
                or data.get("session") != self.session
                or data.get("id") in self.request_ids
                or not isinstance(data.get("id"), str)
                or len(data["id"]) != 32
                or type(data.get("stamp")) not in (float, int)
                or not 0 <= self.wall_time() - data["stamp"] <= .5):
            return
        self.request_ids.add(data["id"])
        now = time.monotonic()
        if (self.core.phase != "FLY" or self.pwm is None
                or not self.peer_watch.fresh(self.wall_time(), now)
                or self.peer.get("phase") != "PWM_ACTION"
                or self.peer.get("healthy") is not True or self.graph_errors
                or not self.pwm.healthy()):
            return
        snapshot, telemetry = self.health.observe()
        errors = (flight_reasons(snapshot, require_rc=True)
                  + hardware_errors(telemetry, self.cfg))
        target = self.geometry.target_ned_m(self.core.origin)
        error = [a-b for a, b in zip(target, telemetry["position"])]
        speed = math.sqrt(sum(v*v for v in telemetry["velocity"]))
        if (math.hypot(*error[:2]) > self.geometry.waypoint_xy_tolerance_m
                or abs(error[2]) > self.geometry.waypoint_height_tolerance_m
                or speed > self.geometry.waypoint_speed_tolerance_m_s):
            errors.append("terminal position or speed not stable at PWM request")
        if errors:
            self.core.stop("; ".join(errors), now)
            return
        nonce = self.core.authorize_open(now)
        if nonce is None:
            return
        try:
            self.pwm_receipt = self.pwm.open(self.geometry.pwm_open_us,
                                             latest_start_at=self.wall_time() + .15)
            self.pwm_started = time.monotonic()
            self.core.pwm_nonce = nonce
            self.core.pwm_open_count += 1
            self.core.pwm_receipt = self.pwm_receipt
            self.core.pwm_opened_at = self.wall_time()
        except (RuntimeError, OSError, ValueError) as exc:
            self.pwm_result = "PWM action failed: " + str(exc)
            self.core.pwm_result = self.pwm_result
            self.core.stop(self.pwm_result, now)

    def tick(self):
        now = time.monotonic()
        if self.role == "supervisor":
            if self.pwm is not None:
                try:
                    if self.pwm_started is not None and (
                            self.core.phase != "FLY" or
                            now - self.pwm_started >= self.geometry.pwm_output_s):
                        self.pwm.close()
                        self.pwm = None
                        if self.core.phase == "FLY":
                            self.pwm_result = "EMPTY_PWM_COMPLETED"
                            self.core.pwm_result = self.pwm_result
                        else:
                            self.pwm_result = "PWM interrupted by flight fault"
                            self.core.pwm_result = self.pwm_result
                    else:
                        self.pwm.heartbeat()
                except (RuntimeError, OSError) as exc:
                    self.pwm_result = "PWM fault: " + str(exc)
                    self.core.pwm_result = self.pwm_result
                    self.core.stop(self.pwm_result, now)
                    try:
                        self.pwm.close()
                    except (RuntimeError, OSError) as close_exc:
                        self.core.reason += "; PWM close failed: " + str(close_exc)
                    self.pwm = None
        elif (self.peer_watch.fresh(self.wall_time(), now)
              and self.peer.get("phase") == "FLY"
              and self.peer.get("pwm_result") == "EMPTY_PWM_COMPLETED"
              and self.peer.get("pwm_open_count") == 1
              and self.core.core.phase == "PWM_ACTION"
              and self.core.action_pending):
            self.core.completed(True, now)
        if self.role == "mission":
            self.core.b_ready_for_pwm, self.core.b_departed = self.b_task_status(now)
        super().tick()
        if self.trace is not None:
            _, telemetry = self.health.observe()
            origin = self.core.origin if self.role == "supervisor" else self.peer.get("origin")
            target = None
            if origin is not None:
                target = self.geometry.target_ned_m(origin)
                if self.role == "mission" and self.core.last_phase == "TAKEOFF":
                    target = [origin[0], origin[1], target[2]]
                phase = self.peer.get("phase") if self.role == "supervisor" else self.core.last_phase
                if phase in ("RETURN_TRANSLATE", "RETURN_SETTLE", "LAND_REQUESTED"):
                    target = self.geometry.post_pwm_target_ned_m(origin)
            position = telemetry["position"]
            error = ([a-b for a,b in zip(target,position)] if target is not None else None)
            row = dict(monotonic_at=time.monotonic(), wall_at=self.wall_time(),
                       role=self.role, phase=(self.core.phase if self.role == "supervisor"
                                              else self.core.last_phase),
                       origin_ned_m=origin, target_ned_m=target, position_ned_m=position,
                       velocity_ned_m_s=telemetry["velocity"],
                       target_height_m=(origin[2]-target[2] if target is not None else None),
                       measured_height_m=(origin[2]-position[2] if origin is not None else None),
                       vertical_velocity_down_m_s=telemetry["velocity"][2],
                       position_error_ned_m=error,
                       reason=(self.core.reason if self.role == "supervisor" else
                               "; ".join(self.peer.get("health_errors", []))),
                       pwm_result=(self.core.pwm_result if self.role == "supervisor" else
                                   self.peer.get("pwm_result")))
            self.trace.write(json.dumps(trace_value(row), allow_nan=False) + "\n")
        if (self.role == "mission" and self.core.action_pending
                and not self.core.stop_latched
                and self.peer.get("phase") == "FLY"
                and self.peer_watch.fresh(self.wall_time(), time.monotonic())
                and now - self.last_open_request >= .1):
            self.request("open", "terminal stable; request one empty-claw action")
            self.last_open_request = now

    def destroy_node(self):
        if self.pwm is not None:
            self.pwm.close()
            self.pwm = None
        if self.trace is not None:
            self.trace.close()
        return super().destroy_node()


def main():
    import argparse
    import signal
    parser = argparse.ArgumentParser()
    parser.add_argument("role", choices=("supervisor", "mission"))
    args, ros_args = parser.parse_known_args()
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    node = ActionNode(args.role)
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
            rclpy.spin_once(node, timeout_sec=.05)
            if stopping is not None and (
                    args.role != "supervisor"
                    or node.core.phase not in ("LAND", "KILL")
                    or time.monotonic() - stopping > 32):
                break
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
