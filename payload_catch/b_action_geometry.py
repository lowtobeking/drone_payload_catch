"""ROS-free geometry and limits for the B-only rendezvous-and-depart action."""
from dataclasses import dataclass
import math
from pathlib import Path

import yaml


@dataclass(frozen=True)
class BActionGeometry:
    vertical_offset_below_a_m: float
    depart_mocap_y_m: float
    settle_at_meet_s: float
    settle_before_land_s: float
    max_horizontal_speed_m_s: float
    max_vertical_speed_m_s: float
    waypoint_xy_tolerance_m: float
    waypoint_height_tolerance_m: float
    waypoint_speed_tolerance_m_s: float
    takeoff_timeout_s: float
    approach_timeout_s: float
    settle_timeout_s: float
    depart_timeout_s: float
    a_mocap_topic: str = "/payload/mocap/a/odometry_preview"
    b_mocap_topic: str = "/payload/mocap/b/odometry_preview"
    min_vertical_separation_m: float = 0.45
    keepout_xy_m: float = 0.80
    min_takeoff_height_m: float = 0.40

    def meet_target_ned_m(self, a_ned_m):
        """Return B rendezvous point in shared local NED: same XY as A, 0.60 m lower."""
        north, east, down = a_ned_m
        return (
            float(north),
            float(east),
            float(down) + self.vertical_offset_below_a_m,
        )

    def depart_target_ned_m(self, meet_ned_m):
        """Return post-catch departure point: move 1.0 m along mocap -Y (NED -North)."""
        north, east, down = meet_ned_m
        return (
            float(north) + self.depart_mocap_y_m,
            float(east),
            float(down),
        )

    def validate(self):
        values = (
            self.vertical_offset_below_a_m,
            self.depart_mocap_y_m,
            self.settle_at_meet_s,
            self.settle_before_land_s,
            self.max_horizontal_speed_m_s,
            self.max_vertical_speed_m_s,
            self.waypoint_xy_tolerance_m,
            self.waypoint_height_tolerance_m,
            self.waypoint_speed_tolerance_m_s,
            self.takeoff_timeout_s,
            self.approach_timeout_s,
            self.settle_timeout_s,
            self.depart_timeout_s,
            self.min_vertical_separation_m,
            self.keepout_xy_m,
            self.min_takeoff_height_m,
        )
        if not all(type(x) in (int, float) and math.isfinite(x) for x in values):
            raise ValueError("B action geometry contains nonfinite values")
        if (
            not math.isclose(self.vertical_offset_below_a_m, 0.60, abs_tol=1e-6)
            or not math.isclose(self.depart_mocap_y_m, -1.0, abs_tol=1e-6)
        ):
            raise ValueError("B action geometry differs from approved offset/departure")
        if not (
            0.05 <= self.max_horizontal_speed_m_s <= 1.0
            and 0.05 <= self.max_vertical_speed_m_s <= 0.8
            and 0.05 <= self.waypoint_xy_tolerance_m <= 0.30
            and 0.05 <= self.waypoint_height_tolerance_m <= 0.25
            and 0.05 <= self.waypoint_speed_tolerance_m_s <= 0.30
        ):
            raise ValueError("invalid B action speed or tolerance limits")
        if not (
            10.0 <= self.takeoff_timeout_s <= 40.0
            and 10.0 <= self.approach_timeout_s <= 60.0
            and self.settle_at_meet_s < self.settle_timeout_s <= 30.0
            and self.settle_before_land_s < self.settle_timeout_s <= 30.0
            and 8.0 <= self.depart_timeout_s <= 40.0
        ):
            raise ValueError("invalid B action phase timeout")
        for name, topic in (("a_mocap_topic", self.a_mocap_topic),
                            ("b_mocap_topic", self.b_mocap_topic)):
            if not isinstance(topic, str) or not topic.startswith("/"):
                raise ValueError(f"{name} must be an absolute ROS topic")
        if not (
            0.25 <= self.min_vertical_separation_m <= self.vertical_offset_below_a_m
            and 0.30 <= self.keepout_xy_m <= 2.0
            and 0.20 <= self.min_takeoff_height_m <= 1.5
        ):
            raise ValueError("invalid B collision-avoidance margins")
        return self


def load_b_action_geometry(path):
    raw = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    if not isinstance(raw, dict) or raw.pop("schema", None) != "b_action_solo_v1":
        raise ValueError("wrong B action schema")
    return BActionGeometry(**raw).validate()
