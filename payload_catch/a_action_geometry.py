"""ROS-free geometry and limits for the A-only empty-claw action trial."""
from dataclasses import dataclass
import math
from pathlib import Path

import yaml


@dataclass(frozen=True)
class AActionGeometry:
    travel_mocap_x_m: float
    return_mocap_y_m: float
    height_above_takeoff_m: float
    settle_before_pwm_s: float
    max_horizontal_speed_m_s: float
    max_vertical_speed_m_s: float
    waypoint_xy_tolerance_m: float
    waypoint_height_tolerance_m: float
    waypoint_speed_tolerance_m_s: float
    pwm_open_us: int
    pwm_output_s: float
    payload_attached: bool
    takeoff_timeout_s: float
    translate_timeout_s: float
    settle_timeout_s: float
    wait_for_b: bool = False
    wait_b_timeout_s: float = 35.0

    def target_ned_m(self, origin_ned_m):
        north, east, down = origin_ned_m
        return north, east + self.travel_mocap_x_m, down - self.height_above_takeoff_m

    def post_pwm_target_ned_m(self, origin_ned_m):
        north, east, down = self.target_ned_m(origin_ned_m)
        return north + self.return_mocap_y_m, east, down

    def validate(self):
        values = (self.travel_mocap_x_m, self.return_mocap_y_m,
                  self.height_above_takeoff_m,
                  self.settle_before_pwm_s, self.max_horizontal_speed_m_s,
                  self.max_vertical_speed_m_s, self.waypoint_xy_tolerance_m,
                  self.waypoint_height_tolerance_m, self.waypoint_speed_tolerance_m_s,
                  self.pwm_output_s,
                  self.takeoff_timeout_s, self.translate_timeout_s,
                  self.settle_timeout_s)
        if not all(type(x) in (int, float) and math.isfinite(x) for x in values):
            raise ValueError('geometry contains nonfinite values')
        if (self.travel_mocap_x_m != -2.0 or self.return_mocap_y_m != 1.5
                or self.height_above_takeoff_m != 1.0
                or self.payload_attached is not False or self.pwm_open_us != 1700
                or not 1.4 <= self.pwm_output_s <= 1.6):
            raise ValueError('A-only empty-claw trial differs from the approved action')
        if not (10 <= self.takeoff_timeout_s <= 40
                and 8 <= self.translate_timeout_s <= 40
                and self.settle_before_pwm_s < self.settle_timeout_s <= 20):
            raise ValueError('invalid action phase timeout')
        if type(self.wait_for_b) is not bool:
            raise ValueError('wait_for_b must be boolean')
        if (type(self.wait_b_timeout_s) not in (int, float)
                or not math.isfinite(self.wait_b_timeout_s)
                or not 5.0 <= self.wait_b_timeout_s <= 90.0):
            raise ValueError('invalid wait_b_timeout_s')
        return self


def load_action_geometry(path):
    raw = yaml.safe_load(Path(path).read_text(encoding='utf-8'))
    if raw.pop('schema', None) != 'a_action_solo_v1':
        raise ValueError('wrong A action schema')
    return AActionGeometry(**raw).validate()
