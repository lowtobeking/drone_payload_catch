#!/usr/bin/env python3
"""Offline tests for coordinated A-then-B staggered takeoff and collision-free follow."""
import math
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from payload_catch.a_action_geometry import load_action_geometry
from payload_catch.a_action_mission import AActionMission
from payload_catch.ab_action_sync import (
    check_ab_takeoff_clearance,
    is_a_failed_state,
    should_trigger_b_takeoff,
)
from payload_catch.b_action_geometry import load_b_action_geometry
from payload_catch.b_action_mission import BActionMission


class TestABActionSync(unittest.TestCase):
    def test_initial_clearance(self):
        ok, msg = check_ab_takeoff_clearance([0.0, 0.0, 0.0], [0.5, 0.0, 0.0], min_xy_gap_m=0.80)
        self.assertFalse(ok)
        self.assertIn("0.50 m <", msg)

        ok, _ = check_ab_takeoff_clearance([0.0, 0.0, 0.0], [0.0, 0.9, 0.0], min_xy_gap_m=0.80)
        self.assertTrue(ok)

        ok, _ = check_ab_takeoff_clearance(None, [0.0, 1.0, 0.0])
        self.assertFalse(ok)

    def test_trigger_conditions(self):
        origin = [0.0, 0.0, 0.0]
        status, _ = should_trigger_b_takeoff(
            {"phase": "TAKEOFF", "healthy": True}, origin, [0.0, 0.0, -0.30], trigger_height_m=0.40
        )
        self.assertIs(status, False)

        status, reason = should_trigger_b_takeoff(
            {"phase": "TAKEOFF", "healthy": True}, origin, [0.0, 0.0, -0.42], trigger_height_m=0.40
        )
        self.assertIs(status, True)
        self.assertIn("TAKEOFF", reason)

        status, _ = should_trigger_b_takeoff(
            {"phase": "ABORT", "healthy": False}, origin, [0.0, 0.0, -0.50], trigger_height_m=0.40
        )
        self.assertIsNone(status)
        self.assertTrue(is_a_failed_state({"phase": "LAND"}))
        self.assertFalse(is_a_failed_state({"phase": "FLY"}))

    def test_staggered_takeoff_and_follow_no_collision_no_timeout(self):
        a_geom = load_action_geometry(ROOT / "config" / "a_action_wait_b.yaml")
        b_geom = load_b_action_geometry(ROOT / "config" / "b_action_solo.yaml")
        a_mission = AActionMission(a_geom)
        b_mission = BActionMission(b_geom)

        a_origin = [0.0, 0.0, 0.0]
        b_origin = [0.0, 1.2, 0.0]
        ok, _ = check_ab_takeoff_clearance(a_origin, b_origin, min_xy_gap_m=b_geom.keepout_xy_m)
        self.assertTrue(ok)

        a_pos = list(a_origin)
        a_vel = [0.0, 0.0, 0.0]
        b_pos = list(b_origin)
        b_vel = [0.0, 0.0, 0.0]

        a_mission.start(a_origin)
        b_started = False
        b_trigger_time = None
        a_settle_time = None
        pwm_remaining = 0.0
        dt = 0.05
        now = 0.0

        for _ in range(1200):  # max 60 s
            now += dt
            if b_started:
                b_ready = b_mission.phase == "ALIGN_SETTLE"
                b_departed = b_mission.phase in ("DEPART_TRANSLATE", "DEPART_SETTLE", "LAND_REQUESTED")
            else:
                b_ready = False
                b_departed = False

            a_cmd, a_action = a_mission.tick(
                now, a_pos, a_vel, flight_healthy=True,
                b_ready_for_pwm=b_ready, b_departed=b_departed,
            )
            self.assertNotEqual(a_mission.phase, "ABORT", f"A aborted: {a_mission.failure_reason}")
            if a_mission.phase == "SETTLE" and a_settle_time is None:
                a_settle_time = now
            if a_action == "open":
                pwm_remaining = a_geom.pwm_output_s
            elif pwm_remaining > 0.0:
                pwm_remaining -= dt
                if pwm_remaining <= 0.0:
                    a_mission.action_complete(True, now)

            if a_cmd is not None:
                a_vel = list(a_cmd)
                a_pos = [a_pos[i] + a_vel[i] * dt for i in range(3)]
            else:
                a_vel = [0.0, 0.0, 0.0]

            if not b_started:
                trig, _ = should_trigger_b_takeoff(
                    {"phase": a_mission.phase, "healthy": True},
                    a_origin,
                    a_pos,
                    trigger_height_m=0.40,
                )
                self.assertIsNotNone(trig)
                if trig is True:
                    b_mission.start(b_origin)
                    b_started = True
                    b_trigger_time = now

            if b_started and not b_mission.stop_latched:
                b_cmd, _, _ = b_mission.tick(
                    now, b_pos, b_vel, a_pos, flight_healthy=True
                )
                self.assertNotEqual(b_mission.phase, "ABORT", f"B aborted: {b_mission.failure_reason}")
                if b_cmd is not None:
                    b_vel = list(b_cmd)
                    b_pos = [b_pos[i] + b_vel[i] * dt for i in range(3)]
                else:
                    b_vel = [0.0, 0.0, 0.0]

                # Collision safety invariant once both are airborne:
                # either horizontally outside keepout or vertically separated >= min_vertical_separation_m
                if b_pos[2] < b_origin[2] - 0.15:
                    xy_dist = math.hypot(b_pos[0] - a_pos[0], b_pos[1] - a_pos[1])
                    vert_sep = b_pos[2] - a_pos[2]
                    self.assertTrue(
                        xy_dist >= b_geom.keepout_xy_m - 0.02 or vert_sep >= b_geom.min_vertical_separation_m - 0.02,
                        f"unsafe separation at t={now:.2f}s: xy={xy_dist:.3f}, vert={vert_sep:.3f}",
                    )

            if a_mission.phase == "LAND_REQUESTED" and b_mission.phase == "LAND_REQUESTED":
                break

        self.assertTrue(b_started)
        self.assertIsNotNone(b_trigger_time)
        self.assertIsNotNone(a_settle_time)
        # B must have been triggered long before A reached hover settle
        self.assertLess(b_trigger_time, a_settle_time - 3.0)
        self.assertEqual(a_mission.phase, "LAND_REQUESTED")
        self.assertEqual(b_mission.phase, "LAND_REQUESTED")


if __name__ == "__main__":
    unittest.main()
