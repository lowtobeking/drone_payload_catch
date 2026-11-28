"""ROS-free A-only takeoff, PWM action, horizontal return and landing plan."""
import math


class AActionMission:
    def __init__(self, geometry):
        self.geometry = geometry.validate()
        self.phase = 'WAIT'
        self.origin = None
        self.stable_since = None
        self.action_sent = False
        self.stop_latched = False
        self.phase_started = None
        self.flight_started = None
        self.translate_started = None
        self.return_started = None
        self.failure_reason = ''

    def start(self, origin_ned_m):
        if (len(origin_ned_m) != 3 or
                any(type(x) not in (int, float) or not math.isfinite(x)
                    for x in origin_ned_m)):
            raise ValueError('invalid mocap start position')
        self.origin = tuple(origin_ned_m)
        self.phase = 'TAKEOFF'

    def _abort(self, reason):
        self.failure_reason = reason
        self.phase = 'ABORT'
        self.stop_latched = True
        return None, 'land'

    def tick(self, now, position_ned_m, velocity_ned_m, *, flight_healthy,
             b_ready_for_pwm=False, b_departed=False):
        if self.stop_latched or self.origin is None:
            return None, None
        if not math.isfinite(now):
            return self._abort('invalid monotonic time')
        if self.flight_started is None:
            self.flight_started = self.phase_started = now
        if now < self.flight_started or now < self.phase_started:
            return self._abort('monotonic time reversed')
        g = self.geometry
        if (not flight_healthy or len(position_ned_m) != 3 or len(velocity_ned_m) != 3
                or any(not math.isfinite(x) for x in (*position_ned_m, *velocity_ned_m))):
            return self._abort('health lost or invalid telemetry')
        elapsed = now - self.phase_started
        if ((self.phase == 'TAKEOFF' and elapsed > g.takeoff_timeout_s)
                or (self.phase == 'TRANSLATE' and now - self.translate_started > g.translate_timeout_s)
                or (self.phase == 'SETTLE' and elapsed > g.settle_timeout_s)
                or (self.phase == 'WAIT_B_ALIGN' and elapsed > g.wait_b_timeout_s)
                or (self.phase == 'PWM_ACTION' and elapsed > g.pwm_output_s + 1.0)
                or (self.phase == 'WAIT_B_DEPART' and elapsed > g.wait_b_timeout_s)
                or (self.phase == 'RETURN_TRANSLATE' and
                    now - self.return_started > g.translate_timeout_s)
                or (self.phase == 'RETURN_SETTLE' and elapsed > g.settle_timeout_s)):
            return self._abort(self.phase + ' timeout')
        end = g.target_ned_m(self.origin)
        post_pwm = g.post_pwm_target_ned_m(self.origin)
        takeoff = (self.origin[0], self.origin[1], end[2])
        target = (takeoff if self.phase == 'TAKEOFF' else
                  post_pwm if self.phase in ('RETURN_TRANSLATE', 'RETURN_SETTLE') else end)
        error = [target[i]-position_ned_m[i] for i in range(3)]
        xy_dist = math.hypot(*error[:2])
        speed = math.sqrt(sum(v*v for v in velocity_ned_m))
        stable = (xy_dist <= g.waypoint_xy_tolerance_m
                  and abs(error[2]) <= g.waypoint_height_tolerance_m
                  and speed <= g.waypoint_speed_tolerance_m_s)
        if self.phase == 'TAKEOFF' and stable:
            self.phase = 'TRANSLATE'
            self.phase_started = now
            self.translate_started = now
            self.stable_since = None
        elif self.phase == 'TRANSLATE' and stable:
            self.phase = 'SETTLE'
            self.phase_started = now
            self.stable_since = now
        elif self.phase == 'SETTLE':
            if not stable:
                self.phase = 'TRANSLATE'
                self.stable_since = None
                self.phase_started = now
            elif now-self.stable_since >= g.settle_before_pwm_s:
                if g.wait_for_b:
                    self.phase = 'WAIT_B_ALIGN'
                    self.phase_started = now
                    return [0., 0., 0.], None
                self.phase = 'PWM_ACTION'
                self.phase_started = now
                self.action_sent = True
                return [0., 0., 0.], 'open'
        elif self.phase == 'WAIT_B_ALIGN':
            if b_ready_for_pwm and stable:
                self.phase = 'PWM_ACTION'
                self.phase_started = now
                self.action_sent = True
                return [0., 0., 0.], 'open'
            if stable:
                return [0., 0., 0.], None
        elif self.phase == 'PWM_ACTION':
            if not stable:
                return self._abort('position or speed lost during PWM action')
            return [0., 0., 0.], None
        elif self.phase == 'WAIT_B_DEPART':
            if b_departed:
                self.phase = 'RETURN_TRANSLATE'
                self.phase_started = self.return_started = now
                self.stable_since = None
            elif stable:
                return [0., 0., 0.], None
        elif self.phase == 'RETURN_TRANSLATE' and stable:
            self.phase = 'RETURN_SETTLE'
            self.phase_started = now
            self.stable_since = now
        elif self.phase == 'RETURN_SETTLE':
            if not stable:
                self.phase = 'RETURN_TRANSLATE'
                self.stable_since = None
            elif now - self.stable_since >= g.settle_before_pwm_s:
                self.phase = 'LAND_REQUESTED'
                self.stop_latched = True
                return None, 'land'
        if self.phase != 'TAKEOFF':
            target = (post_pwm if self.phase in ('RETURN_TRANSLATE', 'RETURN_SETTLE')
                      else end)
            error = [target[i]-position_ned_m[i] for i in range(3)]
        if self.phase == 'RETURN_SETTLE':
            return [0., 0., 0.], None
        xy = [1.0*error[0], 1.0*error[1]]
        scale = min(1., g.max_horizontal_speed_m_s/max(math.hypot(*xy), 1e-9))
        return [xy[0]*scale, xy[1]*scale,
                max(-g.max_vertical_speed_m_s,
                    min(g.max_vertical_speed_m_s, 1.5*error[2]))], None

    def action_complete(self, confirmed, now):
        if self.phase != 'PWM_ACTION':
            raise ValueError('PWM action was not requested')
        if not confirmed:
            return self._abort('PWM action failed')[1]
        if (not math.isfinite(now) or self.phase_started is None
                or now < self.phase_started):
            return self._abort('invalid PWM completion time')[1]
        if self.geometry.wait_for_b:
            self.phase = 'WAIT_B_DEPART'
            self.phase_started = now
            self.stable_since = None
            return None
        self.phase = 'RETURN_TRANSLATE'
        self.phase_started = self.return_started = now
        self.stable_since = None
        return None
