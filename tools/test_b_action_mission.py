import unittest
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from payload_catch.b_action_geometry import load_b_action_geometry
from payload_catch.b_action_mission import BActionMission
from payload_catch.b_action_runtime import (
    B_ACTION_SCOPE,
    BActionFlight,
    BActionFlightConfig,
    BActionSupervisor,
    b_action_digest,
    b_code_digest,
    b_receipt_errors,
)
from payload_catch.mocap_odometry import OdometryBuilder, load_config as load_mocap_config


class BActionMissionTests(unittest.TestCase):
    def setUp(self):
        self.geometry = load_b_action_geometry(ROOT / "config/b_action_solo.yaml")
        self.a_pos = (1.2, -0.8, -1.0)
        self.b_origin = (-1.5, 2.3, -0.1)
        self.mission = BActionMission(self.geometry)
        self.mission.start(self.b_origin)

    def test_meet_and_depart_coordinates(self):
        meet = self.geometry.meet_target_ned_m(self.a_pos)
        self.assertAlmostEqual(meet[0], 1.2)
        self.assertAlmostEqual(meet[1], -0.8)
        self.assertAlmostEqual(meet[2], -0.4)  # 60 cm lower in NED (+0.60 Down)
        depart = self.geometry.depart_target_ned_m(meet)
        self.assertAlmostEqual(depart[0], 0.2)  # mocap -Y == NED North -1.0 m
        self.assertAlmostEqual(depart[1], -0.8)
        self.assertAlmostEqual(depart[2], -0.4)

    def test_arbitrary_takeoff_origins_converge_to_planeA_rendezvous(self):
        zero = (0.0, 0.0, 0.0)
        for origin in ((0.0, 0.0, 0.0), (-2.0, 3.0, -0.2), (3.5, -1.7, 0.3)):
            mission = BActionMission(self.geometry)
            mission.start(origin)
            cmd, target, action = mission.tick(0.0, origin, zero, self.a_pos, flight_healthy=True)
            self.assertEqual(mission.phase, "TAKEOFF")
            self.assertEqual(target, (origin[0], origin[1], self.a_pos[2] + 0.60))
            self.assertIsNone(action)

            takeoff_done = (origin[0], origin[1], self.a_pos[2] + 0.60)
            mission.tick(1.0, takeoff_done, zero, self.a_pos, flight_healthy=True)
            self.assertEqual(mission.phase, "APPROACH")

            cmd, target, _ = mission.tick(2.0, takeoff_done, zero, self.a_pos, flight_healthy=True)
            self.assertEqual(target, (self.a_pos[0], self.a_pos[1], self.a_pos[2] + 0.60))
            # Velocity points toward planeA
            self.assertEqual(cmd[0] > 0, self.a_pos[0] > origin[0])
            self.assertEqual(cmd[1] > 0, self.a_pos[1] > origin[1])

    def test_full_mission_flow_takeoff_meet_settle_depart_land(self):
        zero = (0.0, 0.0, 0.0)
        meet = self.geometry.meet_target_ned_m(self.a_pos)
        depart = self.geometry.depart_target_ned_m(meet)

        self.mission.tick(0.0, self.b_origin, zero, self.a_pos, flight_healthy=True)
        self.assertEqual(self.mission.phase, "TAKEOFF")

        # Vertical climb completes at B origin XY, meet altitude
        self.mission.tick(2.0, (self.b_origin[0], self.b_origin[1], meet[2]), zero, self.a_pos, flight_healthy=True)
        self.assertEqual(self.mission.phase, "APPROACH")

        # Approach completes when reaching planeA XY & -0.60m Z
        self.mission.tick(5.0, meet, zero, self.a_pos, flight_healthy=True)
        self.assertEqual(self.mission.phase, "ALIGN_SETTLE")

        # Settle instability resets back to APPROACH
        self.mission.tick(6.0, (meet[0] + 0.3, meet[1], meet[2]), zero, self.a_pos, flight_healthy=True)
        self.assertEqual(self.mission.phase, "APPROACH")
        self.mission.tick(7.0, meet, zero, self.a_pos, flight_healthy=True)
        self.assertEqual(self.mission.phase, "ALIGN_SETTLE")

        # Continuous 2.0 s settle triggers DEPART_TRANSLATE
        cmd, _, action = self.mission.tick(8.9, meet, zero, self.a_pos, flight_healthy=True)
        self.assertEqual(self.mission.phase, "ALIGN_SETTLE")
        self.assertEqual(cmd, [0.0, 0.0, 0.0])
        self.assertIsNone(action)

        cmd, target, action = self.mission.tick(9.0, meet, zero, self.a_pos, flight_healthy=True)
        self.assertEqual(self.mission.phase, "DEPART_TRANSLATE")
        self.assertEqual(target, depart)
        self.assertLess(cmd[0], 0.0)  # Moving along mocap -Y (NED North negative)
        self.assertAlmostEqual(cmd[1], 0.0)
        self.assertIsNone(action)

        # Reach depart target and settle 2.0 s -> land
        self.mission.tick(13.0, depart, zero, self.a_pos, flight_healthy=True)
        self.assertEqual(self.mission.phase, "DEPART_SETTLE")
        self.assertIsNone(self.mission.tick(14.9, depart, zero, self.a_pos, flight_healthy=True)[2])
        cmd, _, action = self.mission.tick(15.0, depart, zero, self.a_pos, flight_healthy=True)
        self.assertIsNone(cmd)
        self.assertEqual(action, "land")
        self.assertEqual(self.mission.phase, "LAND_REQUESTED")

    def test_px4_relative_offset_mapping_ignores_px4_origin_shift(self):
        flight = BActionFlight(self.geometry)
        b_mocap = (0.0, 0.0, 0.0)
        b_px4 = (10.0, -5.0, 0.2)
        vel, px4_target, land = flight.step(
            0.0, "FLY", b_mocap, b_mocap, (0.0, 0.0, 0.0), self.a_pos, b_px4
        )
        self.assertFalse(land)
        self.assertIsNotNone(vel)
        self.assertEqual(flight.last_phase, "TAKEOFF")
        self.assertAlmostEqual(px4_target[0], 10.0)
        self.assertAlmostEqual(px4_target[1], -5.0)
        self.assertAlmostEqual(px4_target[2], -0.2)

        # Climb to meet altitude -> transitions to APPROACH toward planeA XY
        b_mocap_up = (0.0, 0.0, -0.4)
        b_px4_up = (10.0, -5.0, -0.2)
        vel, px4_target, land = flight.step(
            1.0, "FLY", b_mocap, b_mocap_up, (0.0, 0.0, 0.0), self.a_pos, b_px4_up
        )
        self.assertEqual(flight.last_phase, "APPROACH")
        self.assertAlmostEqual(px4_target[0], b_px4_up[0] + (self.a_pos[0] - b_mocap_up[0]))
        self.assertAlmostEqual(px4_target[1], b_px4_up[1] + (self.a_pos[1] - b_mocap_up[1]))
        self.assertAlmostEqual(px4_target[2], b_px4_up[2] + (self.a_pos[2] + 0.60 - b_mocap_up[2]))

    def test_missing_planeA_or_health_loss_requests_land(self):
        cmd, _, action = self.mission.tick(0.0, self.b_origin, (0.0, 0.0, 0.0), None, flight_healthy=True)
        self.assertIsNone(cmd)
        self.assertEqual(action, "land")
        self.assertEqual(self.mission.phase, "ABORT")

        m2 = BActionMission(self.geometry)
        m2.start(self.b_origin)
        cmd, _, action = m2.tick(0.0, self.b_origin, (0.0, 0.0, 0.0), self.a_pos, flight_healthy=False)
        self.assertIsNone(cmd)
        self.assertEqual(action, "land")
        self.assertEqual(m2.phase, "ABORT")

    def test_b_supervisor_start_and_config_validation(self):
        cfg = BActionFlightConfig(
            hostname="FAKE_B",
            board_serial="FAKE_B_SERIAL",
            site_checked=True,
            payload_removed=True,
        ).validate()
        sup = BActionSupervisor(cfg, self.geometry, execute=True)
        sup.phase = "READY"
        telemetry = dict(
            position=list(self.b_origin),
            px4_position=[1.0, 2.0, -0.1],
            heading=0.0,
            landed=True,
            armed=False,
            reset_counters=[0] * 5,
        )
        self.assertTrue(sup.start(1.0, telemetry, []))
        self.assertEqual(sup.state("sess", 1.0)["px4_origin"], [1.0, 2.0, -0.1])
        self.assertEqual(sup.state("sess", 1.0)["scope"], "b_action_solo_v1")

    def test_b_mocap_config_and_receipt_validation(self):
        cfg_m, transform = load_mocap_config(ROOT / "config/mocap_b.solo_flight.yaml")
        self.assertEqual(cfg_m["scope"], "b_solo_flight")
        self.assertEqual(cfg_m["tracker"], "planeB")
        self.assertEqual(cfg_m["sensor"], 1)
        self.assertEqual(cfg_m["expected_system_id"], 2)
        builder = OdometryBuilder(cfg_m, transform)
        self.assertTrue(builder.cfg["output_topic"].startswith("/px4_1/"))

        cfg = BActionFlightConfig(
            hostname="FAKE_B",
            board_serial="FAKE_B_SERIAL",
            site_checked=True,
            payload_removed=True,
        ).validate()
        identity = {"hostname": "FAKE_B", "board_serial": "FAKE_B_SERIAL", "boot_id": "BOOT_B"}
        receipt = dict(
            schema=B_ACTION_SCOPE,
            scope=B_ACTION_SCOPE,
            passed=True,
            checked_at=100.0,
            drone_ids=[1],
            system_id=2,
            battery_min=0.4,
            rc=True,
            gps=False,
            release_allowed=False,
            config_digest=cfg.digest,
            code_digest=b_code_digest(ROOT),
            action_digest=b_action_digest(ROOT / "config/b_action_solo.yaml"),
            identity=identity,
            params_checked=[1],
            param_profile="indoor",
            params_sha256="a" * 64,
        )
        self.assertEqual(
            b_receipt_errors(
                receipt,
                cfg,
                identity,
                b_code_digest(ROOT),
                110.0,
                action_digest=b_action_digest(ROOT / "config/b_action_solo.yaml"),
            ),
            [],
        )
        bad = dict(receipt, system_id=1)
        self.assertTrue(
            b_receipt_errors(
                bad,
                cfg,
                identity,
                b_code_digest(ROOT),
                110.0,
                action_digest=b_action_digest(ROOT / "config/b_action_solo.yaml"),
            )
        )

    def test_collision_avoidance_blocks_approach_and_pushes_out_when_too_close(self):
        geometry = load_b_action_geometry(ROOT / "config/b_action_solo.yaml")
        mission = BActionMission(geometry)
        origin = (-1.5, 0.0, 0.0)
        mission.start(origin)
        zero = (0.0, 0.0, 0.0)
        a_ground = (0.0, 0.0, -0.1)
        # B is far from A (1.5 m >= keepout 0.8 m) while A is still low -> B holds at 0.40 m, stays in TAKEOFF.
        vel, tgt, act = mission.tick(0.0, (-1.5, 0.0, -0.4), zero, a_ground, flight_healthy=True)
        self.assertEqual(mission.phase, "TAKEOFF")
        self.assertIsNone(act)
        self.assertAlmostEqual(tgt[2], -0.4)
        # Once A climbs to 1.0 m (-1.0), vertical separation is 0.60 >= 0.45 -> enters APPROACH.
        a_hover = (0.0, 0.0, -1.0)
        vel, tgt, act = mission.tick(1.0, (-1.5, 0.0, -0.4), zero, a_hover, flight_healthy=True)
        self.assertEqual(mission.phase, "APPROACH")
        self.assertGreater(vel[0], 0.0)
        # If vertical separation drops below 0.45 m outside keepout, horizontal velocity is zeroed.
        vel, _, _ = mission.tick(2.0, (-1.2, 0.0, -0.7), zero, a_hover, flight_healthy=True)
        self.assertEqual(vel[:2], [0.0, 0.0])
        self.assertGreater(vel[2], 0.0)
        # If vertical separation drops below 0.45 m INSIDE keepout (< 0.80 m), B pushes radially away from A.
        vel, _, _ = mission.tick(3.0, (-0.3, 0.0, -0.7), zero, a_hover, flight_healthy=True)
        self.assertLess(vel[0], 0.0)
        self.assertGreater(vel[2], 0.0)

    def test_takeoff_aborts_if_a_too_low_inside_keepout(self):
        geometry = load_b_action_geometry(ROOT / "config/b_action_solo.yaml")
        mission = BActionMission(geometry)
        mission.start((0.2, 0.0, 0.0))
        vel, tgt, act = mission.tick(0.0, (0.2, 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), flight_healthy=True)
        self.assertEqual(mission.phase, "ABORT")
        self.assertEqual(act, "land")

    def test_optional_battery_check_disabled_for_buck_supply(self):
        import math
        from payload_catch.b_action_runtime import b_preflight_errors
        from payload_catch.fcu_params import check_params
        from payload_catch.preflight_health import EST_BAD, FAILSAFE_FATAL, Snapshot
        from payload_catch.safety_runtime import flight_reasons

        cfg_no_batt = BActionFlightConfig(
            hostname="nvidia-desktop",
            board_serial="1612425620180",
            site_checked=True,
            payload_removed=True,
            require_battery=False,
        ).validate()
        cfg_strict = BActionFlightConfig(
            hostname="nvidia-desktop",
            board_serial="1612425620180",
            site_checked=True,
            payload_removed=True,
            require_battery=True,
        ).validate()
        snap = Snapshot(
            n_lpos=3, xy_valid_frac=1.0, z_valid_frac=1.0, v_valid_frac=1.0,
            dead_reckoning_frac=0.0, heading_good_frac=1.0, max_eph=0.1, max_epv=0.1,
            n_failsafe=3, failsafe={k: False for k, _ in FAILSAFE_FATAL},
            n_est=3, est={**{k: False for k in EST_BAD}, "cs_tilt_align": True, "cs_yaw_align": True},
            n_batt=0, batt_connected=False, batt_warning_max=math.inf, batt_remaining_min=math.nan,
            n_status=3, checks_pass=True, n_att=3, att_valid=True, n_rc=3, rc_valid=True,
            ages=dict(lpos=0.1, att=0.1, status=0.1, failsafe=0.1, est=0.1, batt=math.inf, rc=0.1),
        )
        tel = dict(
            source_ok=True, b_mocap_ok=True, a_mocap_ok=True, identity_ok=True,
            land_fresh=True, armed=False, landed=True, voltage=math.nan,
        )
        self.assertEqual(b_preflight_errors(snap, tel, cfg_no_batt), [])
        self.assertEqual(flight_reasons(snap, require_rc=True, require_battery=False), [])
        self.assertTrue(b_preflight_errors(snap, tel, cfg_strict))
        self.assertTrue(flight_reasons(snap, require_rc=True, require_battery=True))
        params = dict(
            MPC_THR_MIN=0.12, MPC_THR_HOVER=0.45, COM_RCL_EXCEPT=0, MPC_XY_VEL_MAX=2.0,
            COM_OBL_RC_ACT=4, COM_OF_LOSS_T=0.2, NAV_RCL_ACT=3, COM_RC_LOSS_T=0.5,
            COM_LOW_BAT_ACT=0, GF_MAX_HOR_DIST=6.0, GF_MAX_VER_DIST=3.0, GF_ACTION=4,
            RTL_RETURN_ALT=2.0, EKF2_GPS_CTRL=0, EKF2_EV_CTRL=11, EKF2_BARO_CTRL=1,
            EKF2_HGT_REF=3, EKF2_MAG_TYPE=5, SENS_BOARD_ROT=0, COM_RC_IN_MODE=3,
            RC_MAP_KILL_SW=7, RC_MAP_FLTMODE=5,
            COM_FLTMODE1=0, COM_FLTMODE2=2, COM_FLTMODE3=4, COM_FLTMODE4=-1, COM_FLTMODE5=-1, COM_FLTMODE6=-1,
        )
        self.assertFalse(any(i.level == "fail" for i in check_params(params, "indoor", require_complete=True, require_battery=False)))
        self.assertTrue(any(i.level == "fail" for i in check_params(params, "indoor", require_complete=True, require_battery=True)))


if __name__ == "__main__":
    unittest.main()
