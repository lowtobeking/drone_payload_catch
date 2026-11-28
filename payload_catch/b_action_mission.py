"""ROS-free B-only takeoff, rendezvous below planeA, -Y departure and landing plan."""
import math


def _valid_vec3(vec):
    return (
        isinstance(vec, (list, tuple))
        and len(vec) == 3
        and all(type(x) in (int, float) and math.isfinite(x) for x in vec)
    )


class BActionMission:
    """State machine: TAKEOFF -> APPROACH -> ALIGN_SETTLE -> DEPART_TRANSLATE -> DEPART_SETTLE -> LAND_REQUESTED."""

    def __init__(self, geometry):
        self.geometry = geometry.validate()
        self.phase = "WAIT"
        self.origin = None
        self.catch_anchor = None
        self.stable_since = None
        self.stop_latched = False
        self.phase_started = None
        self.flight_started = None
        self.approach_started = None
        self.depart_started = None
        self.failure_reason = ""

    def start(self, b_origin_ned_m):
        if not _valid_vec3(b_origin_ned_m):
            raise ValueError("invalid B mocap start position")
        self.origin = tuple(float(x) for x in b_origin_ned_m)
        self.phase = "TAKEOFF"

    def _abort(self, reason):
        self.failure_reason = reason
        self.phase = "ABORT"
        self.stop_latched = True
        return None, None, "land"

    def _is_stable(self, target_ned_m, b_pos_ned_m, b_vel_ned_m):
        g = self.geometry
        error = [target_ned_m[i] - b_pos_ned_m[i] for i in range(3)]
        xy_dist = math.hypot(error[0], error[1])
        speed = math.sqrt(sum(v * v for v in b_vel_ned_m))
        return (
            xy_dist <= g.waypoint_xy_tolerance_m
            and abs(error[2]) <= g.waypoint_height_tolerance_m
            and speed <= g.waypoint_speed_tolerance_m_s
        ), error

    def current_target(self, a_pos_ned_m):
        """Return active mocap NED target for the current phase."""
        g = self.geometry
        if self.phase == "TAKEOFF":
            meet = g.meet_target_ned_m(a_pos_ned_m)
            safe_floor_z = self.origin[2] - g.min_takeoff_height_m
            target_z = min(meet[2], safe_floor_z) if meet[2] > self.origin[2] else meet[2]
            return (self.origin[0], self.origin[1], target_z)
        if self.phase in ("APPROACH", "ALIGN_SETTLE"):
            return g.meet_target_ned_m(a_pos_ned_m)
        if self.phase in ("DEPART_TRANSLATE", "DEPART_SETTLE", "LAND_REQUESTED"):
            return g.depart_target_ned_m(self.catch_anchor)
        return None

    def tick(self, now, b_pos_ned_m, b_vel_ned_m, a_pos_ned_m, *, flight_healthy):
        """Advance mission one step. Returns (velocity_ned_m_s, target_ned_m, action)."""
        if self.stop_latched or self.origin is None:
            return None, None, None
        if not math.isfinite(now):
            return self._abort("invalid monotonic time")
        if self.flight_started is None:
            self.flight_started = self.phase_started = now
        if now < self.flight_started or now < self.phase_started:
            return self._abort("monotonic time reversed")
        if not flight_healthy or not (_valid_vec3(b_pos_ned_m) and _valid_vec3(b_vel_ned_m)):
            return self._abort("B health lost or invalid telemetry")
        if self.phase in ("TAKEOFF", "APPROACH", "ALIGN_SETTLE") and not _valid_vec3(a_pos_ned_m):
            return self._abort("planeA mocap position missing or invalid")

        g = self.geometry
        elapsed = now - self.phase_started
        if (
            (self.phase == "TAKEOFF" and elapsed > g.takeoff_timeout_s)
            or (self.phase == "APPROACH" and now - self.approach_started > g.approach_timeout_s)
            or (self.phase == "ALIGN_SETTLE" and elapsed > g.settle_timeout_s)
            or (self.phase == "DEPART_TRANSLATE" and now - self.depart_started > g.depart_timeout_s)
            or (self.phase == "DEPART_SETTLE" and elapsed > g.settle_timeout_s)
        ):
            return self._abort(self.phase + " timeout")

        target = self.current_target(a_pos_ned_m)
        stable, error = self._is_stable(target, b_pos_ned_m, b_vel_ned_m)
        vert_sep = (b_pos_ned_m[2] - a_pos_ned_m[2]) if _valid_vec3(a_pos_ned_m) else math.inf
        xy_from_a = (
            math.hypot(b_pos_ned_m[0] - a_pos_ned_m[0], b_pos_ned_m[1] - a_pos_ned_m[1])
            if _valid_vec3(a_pos_ned_m)
            else math.inf
        )
        sep_ok = vert_sep >= g.min_vertical_separation_m

        if self.phase == "TAKEOFF":
            meet_z = g.meet_target_ned_m(a_pos_ned_m)[2]
            safe_floor_z = self.origin[2] - g.min_takeoff_height_m
            if meet_z > safe_floor_z and xy_from_a < g.keepout_xy_m:
                return self._abort("planeA too low inside keepout radius")
            if stable and sep_ok:
                self.phase = "APPROACH"
                self.phase_started = now
                self.approach_started = now
                self.stable_since = None
        elif self.phase == "APPROACH" and stable and sep_ok:
            self.phase = "ALIGN_SETTLE"
            self.phase_started = now
            self.stable_since = now
        elif self.phase == "ALIGN_SETTLE":
            if not stable or not sep_ok:
                self.phase = "APPROACH"
                self.stable_since = None
                self.phase_started = now
            elif now - self.stable_since >= g.settle_at_meet_s:
                self.catch_anchor = g.meet_target_ned_m(a_pos_ned_m)
                self.phase = "DEPART_TRANSLATE"
                self.phase_started = now
                self.depart_started = now
                self.stable_since = None
        elif self.phase == "DEPART_TRANSLATE" and stable:
            self.phase = "DEPART_SETTLE"
            self.phase_started = now
            self.stable_since = now
        elif self.phase == "DEPART_SETTLE":
            if not stable:
                self.phase = "DEPART_TRANSLATE"
                self.phase_started = now
                self.stable_since = None
            elif now - self.stable_since >= g.settle_before_land_s:
                self.phase = "LAND_REQUESTED"
                self.stop_latched = True
                return None, target, "land"

        target = self.current_target(a_pos_ned_m)
        if self.phase in ("ALIGN_SETTLE", "DEPART_SETTLE"):
            return [0.0, 0.0, 0.0], target, None

        error = [target[i] - b_pos_ned_m[i] for i in range(3)]
        vz = max(-g.max_vertical_speed_m_s, min(g.max_vertical_speed_m_s, 1.5 * error[2]))
        if self.phase == "APPROACH" and not sep_ok:
            # Never approach horizontally while vertical separation below planeA is violated.
            if xy_from_a < g.keepout_xy_m:
                dx = b_pos_ned_m[0] - a_pos_ned_m[0]
                dy = b_pos_ned_m[1] - a_pos_ned_m[1]
                norm = math.hypot(dx, dy)
                if norm < 1e-6:
                    return [-g.max_horizontal_speed_m_s, 0.0, vz], target, None
                s = g.max_horizontal_speed_m_s / norm
                return [dx * s, dy * s, vz], target, None
            return [0.0, 0.0, vz], target, None
        xy_norm = math.hypot(error[0], error[1])
        scale = min(1.0, g.max_horizontal_speed_m_s / max(xy_norm, 1e-9))
        return [error[0] * scale, error[1] * scale, vz], target, None
