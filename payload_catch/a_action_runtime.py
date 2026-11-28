"""Pure A-only action flight adapter using the solo flight supervisor."""
import hashlib
import math
from pathlib import Path
import uuid

from .a_action_mission import AActionMission
from .solo_validation import SoloSupervisor


def action_digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


class ActionSupervisor(SoloSupervisor):
    def __init__(self, cfg, geometry, *, execute=False):
        super().__init__(cfg, execute=execute)
        self.geometry = geometry
        self.px4_origin = None
        self.stable_since = None
        self.action_nonce = None
        self.pwm_nonce = None
        self.pwm_receipt = None
        self.pwm_opened_at = None
        self.pwm_result = None
        self.pwm_open_count = 0

    def start(self, now, telemetry, errors):
        anchor = telemetry.get("px4_position")
        if (not isinstance(anchor, (list, tuple)) or len(anchor) != 3
                or any(type(value) not in (int, float) or not math.isfinite(value)
                       for value in anchor)):
            errors = list(errors) + ["PX4 position anchor missing or invalid"]
        accepted = super().start(now, telemetry, errors)
        if accepted:
            self.px4_origin = list(anchor)
        return accepted

    def state(self, session, wall):
        data = super().state(session, wall)
        data.update(px4_origin=self.px4_origin,
                    pwm_nonce=self.pwm_nonce, pwm_receipt=self.pwm_receipt,
                    pwm_opened_at=self.pwm_opened_at, pwm_result=self.pwm_result,
                    pwm_open_count=self.pwm_open_count)
        return data

    def tick(self, now, snapshot, telemetry, *, before_errors, task_ok, streamed=False):
        ticket = super().tick(now, snapshot, telemetry, before_errors=before_errors,
                              task_ok=task_ok, streamed=streamed)
        if self.phase == "FLY" and self.origin is not None:
            position = telemetry["position"]
            velocity = telemetry["velocity"]
            target = self.geometry.target_ned_m(self.origin)
            error = [a-b for a, b in zip(target, position)]
            stable = (math.hypot(*error[:2]) <= self.geometry.waypoint_xy_tolerance_m
                and abs(error[2]) <= self.geometry.waypoint_height_tolerance_m
                and math.sqrt(sum(v*v for v in velocity)) <= self.geometry.waypoint_speed_tolerance_m_s)
            self.stable_since = (now if stable and self.stable_since is None else
                                 self.stable_since if stable else None)
        else:
            self.stable_since = None
        return ticket

    def authorize_open(self, now):
        if (self.phase != "FLY" or self.action_nonce is not None
                or self.stable_since is None
                or now - self.stable_since < self.geometry.settle_before_pwm_s):
            return None
        self.action_nonce = uuid.uuid4().hex
        return self.action_nonce


class ActionFlight:
    def __init__(self, geometry):
        self.geometry = geometry
        self.core = AActionMission(geometry)
        self.last_phase = "WAIT"
        self.stop_latched = False
        self.action_pending = False
        self.b_ready_for_pwm = False
        self.b_departed = False

    def velocity(self, now, phase, origin, position, velocity):
        if self.stop_latched:
            return None, False
        if phase in ("PRESTREAM", "MODE", "ARM"):
            self.last_phase = "PRESTREAM"
            return [0., 0., 0.], False
        if phase != "FLY":
            self.last_phase = phase
            return None, False
        if self.core.origin is None:
            self.core.start(origin)
        command, action = self.core.tick(
            now, position, velocity, flight_healthy=True,
            b_ready_for_pwm=self.b_ready_for_pwm, b_departed=self.b_departed,
        )
        self.last_phase = self.core.phase
        if action == "land":
            self.stop_latched = True
            return None, True
        if action == "open":
            self.action_pending = True
        return command, False

    def completed(self, success, now):
        action = self.core.action_complete(success, now)
        self.action_pending = False
        self.stop_latched = action == 'land'
        self.last_phase = self.core.phase
        return action
