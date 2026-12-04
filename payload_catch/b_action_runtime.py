"""B-only action flight adapter using the solo flight supervisor pattern."""
from dataclasses import asdict, dataclass
import hashlib
import json
import math
from pathlib import Path

from .b_action_mission import BActionMission
from .preflight_health import BATTERY_MIN, evaluate
from .solo_validation import ACTIVE, SoloSupervisor, hardware_errors as _base_hw_errors, preflight_errors as _base_preflight_errors

B_ACTION_SCOPE = "b_action_solo_v1"
B_ACTION_CODE_FILES = (
    "payload_catch/b_action_geometry.py",
    "payload_catch/b_action_mission.py",
    "payload_catch/b_action_runtime.py",
    "payload_catch/b_action_node.py",
    "payload_catch/solo_validation.py",
    "payload_catch/solo_validation_node.py",
    "payload_catch/preflight_health.py",
    "payload_catch/safety_runtime.py",
    "payload_catch/px4_iface.py",
    "config/b_action_solo.yaml",
    "config/b_action_flight.example.yaml",
    "launch/b_action_solo_launch.py",
    "tools/b_action_control.py",
    "setup.py",
)


@dataclass(frozen=True)
class BActionFlightConfig:
    scope: str = B_ACTION_SCOPE
    hostname: str = "FILL_ME"
    board_serial: str = "FILL_ME"
    site_checked: bool = False
    payload_removed: bool = False
    require_battery: bool = True
    expected_cells: int = 4
    positioning: str = "external_local"
    height_m: float = 0.4
    hover_s: float = 2.0
    climb_speed: float = 0.3
    xy_speed: float = 0.3
    radius_m: float = 6.0
    max_height_m: float = 2.0
    max_tilt_deg: float = 25.0
    takeoff_timeout_s: float = 25.0
    max_flight_s: float = 110.0

    def validate(self):
        if self.scope != B_ACTION_SCOPE or self.positioning not in ("outdoor_gps", "external_local"):
            raise ValueError("wrong B-only scope / positioning")
        if type(self.site_checked) is not bool or type(self.payload_removed) is not bool:
            raise ValueError("site_checked/payload_removed must be explicit booleans")
        if type(self.require_battery) is not bool:
            raise ValueError("require_battery must be an explicit boolean")
        if type(self.expected_cells) is not int or not 2 <= self.expected_cells <= 12:
            raise ValueError("expected_cells must describe actual battery")
        limits = dict(
            height_m=(0.2, 2.5),
            hover_s=(1.0, 30.0),
            climb_speed=(0.1, 0.8),
            xy_speed=(0.05, 1.0),
            radius_m=(0.5, 10.0),
            max_height_m=(0.8, 3.5),
            max_tilt_deg=(10.0, 35.0),
            takeoff_timeout_s=(10.0, 40.0),
            max_flight_s=(30.0, 150.0),
        )
        for key, (lo, hi) in limits.items():
            val = getattr(self, key)
            if type(val) not in (float, int) or not math.isfinite(val) or not lo <= val <= hi:
                raise ValueError(f"{key} outside acceptance range")
        if self.max_height_m < self.height_m + 0.3:
            raise ValueError("height ceiling must leave margin above target")
        if self.max_flight_s < self.takeoff_timeout_s + self.hover_s + 10.0:
            raise ValueError("max_flight_s too short")
        return self

    @property
    def gps(self):
        return self.positioning == "outdoor_gps"

    @property
    def digest(self):
        return hashlib.sha256(json.dumps(asdict(self), sort_keys=True).encode()).hexdigest()

    def site_errors(self, identity):
        errors = []
        if not self.site_checked or not self.payload_removed:
            errors.append("site inspection and unloaded mechanism must be confirmed")
        for key in ("hostname", "board_serial"):
            if getattr(self, key) in ("", "FILL_ME") or getattr(self, key) != identity.get(key):
                errors.append(key + " mismatch / not configured")
        if not identity.get("boot_id"):
            errors.append("missing boot identity")
        return errors


def load_b_flight_config(path):
    import yaml
    raw = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    if not isinstance(raw, dict):
        raise ValueError("B action flight config must be a mapping")
    return BActionFlightConfig(**raw).validate()


def b_action_digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def b_code_digest(root):
    h = hashlib.sha256()
    for name in B_ACTION_CODE_FILES:
        h.update(name.encode() + b"\0" + (Path(root) / name).read_bytes() + b"\0")
    return h.hexdigest()


def b_hardware_errors(telemetry, cfg, *, require_a_mocap=None):
    out = []
    if require_a_mocap is None:
        require_a_mocap = telemetry.get("require_a_mocap", True)
    if not telemetry.get("source_ok", False):
        out.append("PX4 B source timestamp stale / invalid")
    if telemetry.get("b_mocap_ok") is False:
        out.append("planeB mocap missing/stale")
    if require_a_mocap and telemetry.get("a_mocap_ok") is False:
        out.append("planeA mocap missing/stale")
    if not telemetry.get("identity_ok"):
        out.append("B SYSID2/component1 not freshly verified")
    if not telemetry.get("land_fresh"):
        out.append("land detector missing/stale")
    if cfg.require_battery:
        voltage = telemetry.get("voltage")
        if (
            type(voltage) not in (int, float)
            or not math.isfinite(voltage)
            or not 3.0 * cfg.expected_cells <= voltage <= 4.3 * cfg.expected_cells
        ):
            out.append("battery voltage inconsistent")
    return out


def b_preflight_errors(snapshot, telemetry, cfg, *, ground=True, checks=True):
    out = [
        r["name"]
        for r in evaluate(
            snapshot,
            require_gps=cfg.gps,
            require_rc=True,
            require_battery=cfg.require_battery,
        )
        if r["status"] == "fail" and (checks or r["name"] != "PX4 pre_flight_checks_pass")
    ]
    out += b_hardware_errors(telemetry, cfg)
    if ground and (telemetry.get("armed") or not telemetry.get("landed")):
        out.append("must start landed and disarmed")
    return out


def b_receipt_errors(d, cfg, identity, fingerprint, wall, *, action_digest):
    if not isinstance(d, dict):
        return ["missing B-only preflight receipt"]
    expected = dict(
        schema=B_ACTION_SCOPE,
        scope=B_ACTION_SCOPE,
        passed=True,
        drone_ids=[1],
        system_id=2,
        battery_min=BATTERY_MIN if cfg.require_battery else 0.0,
        rc=True,
        gps=cfg.gps,
        release_allowed=False,
        config_digest=cfg.digest,
        code_digest=fingerprint,
        action_digest=action_digest,
        identity=identity,
        params_checked=[1],
        param_profile="outdoor" if cfg.gps else "indoor",
    )
    out = [key + " mismatch" for key, val in expected.items() if d.get(key) != val]
    at = d.get("checked_at")
    if type(at) not in (int, float) or not math.isfinite(at) or not 0 <= wall - at <= 60:
        out.append("preflight expired / invalid time")
    if (
        not isinstance(d.get("params_sha256"), str)
        or len(d["params_sha256"]) != 64
        or any(c not in "0123456789abcdef" for c in d["params_sha256"])
    ):
        out.append("missing live parameter fingerprint")
    return out


class BActionSupervisor(SoloSupervisor):
    def __init__(self, cfg, geometry, *, execute=False):
        super().__init__(cfg, execute=execute)
        self.geometry = geometry
        self.px4_origin = None

    def start(self, now, telemetry, errors):
        anchor = telemetry.get("px4_position")
        if (
            not isinstance(anchor, (list, tuple))
            or len(anchor) != 3
            or any(type(v) not in (int, float) or not math.isfinite(v) for v in anchor)
        ):
            errors = list(errors) + ["PX4 B position anchor missing or invalid"]
        accepted = super().start(now, telemetry, errors)
        if accepted:
            self.px4_origin = list(anchor)
        return accepted

    def state(self, session, wall):
        data = super().state(session, wall)
        data.update(scope=B_ACTION_SCOPE, px4_origin=self.px4_origin)
        return data

    def tick(self, now, snapshot, telemetry, *, before_errors, task_ok, streamed=False):
        # Override SoloSupervisor's hardware/preflight check with B-specific SYSID2 & mocap checks.
        armed = telemetry.get("armed", False)
        nav = telemetry.get("nav", -1)
        self.armed_seen |= armed and self.phase in ACTIVE | {"LAND"}
        if self.phase in ("CHECK", "READY"):
            errors = list(before_errors) + b_preflight_errors(snapshot, telemetry, self.cfg)
            if not task_ok:
                errors.append("task heartbeat missing / invalid")
            if errors:
                self.good_since = None
                self.phase = "CHECK"
                self.reason = "; ".join(errors)
            else:
                if self.good_since is None:
                    self.good_since = now
                self.phase = "READY" if now - self.good_since >= 3 else "CHECK"
                self.reason = "ready; explicit start required" if self.phase == "READY" else "healthy window"
            return None
        # For ACTIVE / LAND / KILL, temporarily adapt telemetry check via base tick,
        # ensuring b_hardware_errors are also enforced during ACTIVE.
        if self.phase in ACTIVE:
            extra = b_hardware_errors(telemetry, self.cfg)
            if self.phase != "FLY":
                extra += b_preflight_errors(
                    snapshot, telemetry, self.cfg,
                    ground=self.phase != "ARM",
                    checks=not (self.phase == "ARM" and armed),
                )
            before_errors = list(before_errors) + extra
        return super().tick(now, snapshot, telemetry, before_errors=before_errors,
                            task_ok=task_ok, streamed=streamed)


class BActionFlight:
    """Adapter mapping BActionMission mocap-NED targets into PX4 local-NED setpoints."""

    def __init__(self, geometry):
        self.geometry = geometry
        self.core = BActionMission(geometry)
        self.last_phase = "WAIT"
        self.stop_latched = False
        self.last_target_mocap = None
        self.last_px4_target = None

    def step(self, now, phase, origin, b_pos_mocap, b_vel_mocap, a_pos_mocap, b_pos_px4):
        """Compute velocity command and mapped PX4 local-NED position target."""
        if self.stop_latched:
            return None, None, False
        if phase in ("PRESTREAM", "MODE", "ARM"):
            self.last_phase = "PRESTREAM"
            self.last_target_mocap = None
            self.last_px4_target = list(b_pos_px4) if _is_vec3(b_pos_px4) else None
            return [0.0, 0.0, 0.0], self.last_px4_target, False
        if phase != "FLY":
            self.last_phase = phase
            return None, None, False
        if self.core.origin is None:
            self.core.start(origin)
        velocity, target_mocap, action = self.core.tick(
            now, b_pos_mocap, b_vel_mocap, a_pos_mocap, flight_healthy=True
        )
        self.last_phase = self.core.phase
        self.last_target_mocap = list(target_mocap) if target_mocap is not None else None
        px4_target = None
        if target_mocap is not None and _is_vec3(b_pos_mocap) and _is_vec3(b_pos_px4):
            # Map mocap-frame relative offset onto B's current PX4 local frame so
            # arbitrary B/A PX4 local-origin differences do not cause offset drift.
            px4_target = [
                float(b_pos_px4[i] + (target_mocap[i] - b_pos_mocap[i]))
                for i in range(3)
            ]
        self.last_px4_target = px4_target
        if action == "land":
            self.stop_latched = True
            return None, px4_target, True
        return velocity, px4_target, False


def _is_vec3(vec):
    return (
        isinstance(vec, (list, tuple))
        and len(vec) == 3
        and all(type(v) in (int, float) and math.isfinite(v) for v in vec)
    )
