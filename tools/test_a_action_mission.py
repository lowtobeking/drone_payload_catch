import unittest
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from payload_catch.a_action_geometry import load_action_geometry
from payload_catch.a_action_mission import AActionMission
from payload_catch.a_action_runtime import ActionSupervisor
from payload_catch.solo_validation import SoloConfig


class AActionMissionTests(unittest.TestCase):
    def setUp(self):
        self.geometry = load_action_geometry(ROOT/'config/a_action_solo.yaml')
        self.origin = (0.52, 2.57, -0.13)
        self.mission = AActionMission(self.geometry)
        self.mission.start(self.origin)

    def test_mocap_x_negative_maps_to_px4_east_negative(self):
        self.assertAlmostEqual(self.geometry.target_ned_m(self.origin)[1], .57)
        self.assertAlmostEqual(self.geometry.target_ned_m((-1.1, 5.0, -0.4))[1], 3.0)
        returned = self.geometry.post_pwm_target_ned_m(self.origin)
        self.assertAlmostEqual(returned[0], self.origin[0] + 1.5)
        self.assertAlmostEqual(returned[1], self.origin[1] - 2.0)
        self.assertAlmostEqual(returned[2], self.origin[2] - 1.0)

    def test_start_uses_any_finite_px4_origin(self):
        shifted = (1.3, -4.2, 0.7)
        mission = AActionMission(self.geometry)
        mission.start(shifted)
        self.assertEqual(mission.origin, shifted)
        target = self.geometry.target_ned_m(shifted)
        self.assertAlmostEqual(target[0], 1.3)
        self.assertAlmostEqual(target[1], -6.2)
        self.assertAlmostEqual(target[2], -0.3)
        with self.assertRaises(ValueError):
            AActionMission(self.geometry).start((float('nan'), 0., 0.))

    def test_px4_position_anchor_is_separate_from_mocap_origin(self):
        cfg = SoloConfig(hostname="FAKE_A", board_serial="FAKE_BOARD",
            site_checked=True, payload_removed=True, positioning="external_local",
            height_m=1., hover_s=2., climb_speed=.3, xy_speed=.3,
            radius_m=2.8, max_height_m=1.5, takeoff_timeout_s=25.,
            max_flight_s=90.)
        supervisor = ActionSupervisor(cfg, self.geometry, execute=True)
        supervisor.phase = "READY"
        telemetry = dict(position=list(self.origin), px4_position=[1., 2., -.2],
                         heading=.2, landed=True, armed=False,
                         reset_counters=[0] * 5)
        self.assertTrue(supervisor.start(1., telemetry, []))
        self.assertEqual(supervisor.origin, list(self.origin))
        self.assertEqual(supervisor.state("session", 1.)["px4_origin"], [1., 2., -.2])
        missing = ActionSupervisor(cfg, self.geometry, execute=True)
        missing.phase = "READY"
        telemetry["px4_position"] = [float("nan"), 2., -.2]
        self.assertFalse(missing.start(1., telemetry, []))
        self.assertIsNone(missing.state("session", 1.)["px4_origin"])

    def test_takeoff_translate_settle_then_one_open(self):
        zero = (0., 0., 0.)
        command, action = self.mission.tick(0., self.origin, zero, flight_healthy=True)
        self.assertEqual(self.mission.phase, 'TAKEOFF')
        self.assertEqual(command[2], -.3)
        takeoff = (self.origin[0], self.origin[1], self.origin[2]-1.)
        self.mission.tick(1., takeoff, zero, flight_healthy=True)
        self.assertEqual(self.mission.phase, 'TRANSLATE')
        end = self.geometry.target_ned_m(self.origin)
        self.mission.tick(2., end, zero, flight_healthy=True)
        self.assertEqual(self.mission.phase, 'SETTLE')
        self.assertEqual(self.mission.tick(3.9, end, zero, flight_healthy=True)[1], None)
        self.assertEqual(self.mission.tick(4., end, zero, flight_healthy=True)[1], 'open')
        self.assertEqual(self.mission.tick(4.1, end, zero, flight_healthy=True)[1], None)
        self.assertIsNone(self.mission.action_complete(True, 5.5))
        self.assertEqual(self.mission.phase, 'RETURN_TRANSLATE')
        command, action = self.mission.tick(5.6, end, zero, flight_healthy=True)
        self.assertGreater(command[0], 0.)
        self.assertAlmostEqual(command[1], 0.)
        self.assertIsNone(action)
        returned = self.geometry.post_pwm_target_ned_m(self.origin)
        self.assertEqual(self.mission.tick(11., returned, zero, flight_healthy=True)[1], None)
        self.assertEqual(self.mission.phase, 'RETURN_SETTLE')
        self.assertEqual(self.mission.tick(12.9, returned, zero, flight_healthy=True)[1], None)
        self.assertEqual(self.mission.tick(13., returned, zero, flight_healthy=True)[1], 'land')
        self.assertEqual(self.mission.phase, 'LAND_REQUESTED')

    def test_old_solo_boundary_allows_position_outside_action_corridor_after_takeoff(self):
        zero = (0., 0., 0.)
        self.mission.tick(0., self.origin, zero, flight_healthy=True)
        takeoff = (self.origin[0], self.origin[1], self.origin[2]-1.)
        self.mission.tick(1., takeoff, zero, flight_healthy=True)
        command, action = self.mission.tick(2., (self.origin[0]+.5, self.origin[1], takeoff[2]),
                                            zero, flight_healthy=True)
        self.assertIsNotNone(command)
        self.assertIsNone(action)
        self.assertFalse(self.mission.action_sent)

    def test_takeoff_commands_vertical_only_and_corrects_drift(self):
        command, action = self.mission.tick(0., self.origin, (0., 0., 0.), flight_healthy=True)
        self.assertEqual(command[:2], [0., 0.])
        self.assertIsNone(action)
        nearby = (self.origin[0] + .1, self.origin[1], self.origin[2] - .2)
        command, action = self.mission.tick(1., nearby, (0., 0., 0.), flight_healthy=True)
        self.assertLess(command[0], 0.)
        self.assertAlmostEqual(command[1], 0.)
        self.assertIsNone(action)
        drifting = (self.origin[0] + .16, self.origin[1], self.origin[2] - .3)
        command, action = self.mission.tick(2., drifting, (0., 0., 0.), flight_healthy=True)
        self.assertLess(command[0], 0.)
        self.assertAlmostEqual(command[1], 0.)
        self.assertIsNone(action)
        self.assertEqual(self.mission.phase, 'TAKEOFF')
        self.assertFalse(self.mission.action_sent)

    def test_health_loss_requests_land_without_pwm(self):
        command, action = self.mission.tick(0., self.origin, (0., 0., 0.),
                                            flight_healthy=False)
        self.assertIsNone(command)
        self.assertEqual(action, 'land')
        self.assertFalse(self.mission.action_sent)

    def test_takeoff_deadline_requests_land(self):
        self.mission.tick(0., self.origin, (0., 0., 0.), flight_healthy=True)
        command, action = self.mission.tick(25.1, self.origin, (0., 0., 0.), flight_healthy=True)
        self.assertIsNone(command)
        self.assertEqual(action, 'land')
        self.assertFalse(self.mission.action_sent)

    def test_pwm_position_loss_requests_land(self):
        zero = (0., 0., 0.)
        takeoff = (self.origin[0], self.origin[1], self.origin[2]-1.)
        end = self.geometry.target_ned_m(self.origin)
        self.mission.tick(0., self.origin, zero, flight_healthy=True)
        self.mission.tick(1., takeoff, zero, flight_healthy=True)
        self.mission.tick(2., end, zero, flight_healthy=True)
        self.assertEqual(self.mission.tick(4., end, zero, flight_healthy=True)[1], 'open')
        self.assertEqual(self.mission.tick(4.1, end, (0.3, 0., 0.), flight_healthy=True)[1], 'land')

    def test_return_timeout_requests_land(self):
        zero = (0., 0., 0.)
        takeoff = (self.origin[0], self.origin[1], self.origin[2]-1.)
        end = self.geometry.target_ned_m(self.origin)
        self.mission.tick(0., self.origin, zero, flight_healthy=True)
        self.mission.tick(1., takeoff, zero, flight_healthy=True)
        self.mission.tick(2., end, zero, flight_healthy=True)
        self.mission.tick(4., end, zero, flight_healthy=True)
        self.mission.action_complete(True, 5.5)
        self.assertEqual(self.mission.tick(25.6, end, zero, flight_healthy=True)[1], 'land')
        self.assertEqual(self.mission.failure_reason, 'RETURN_TRANSLATE timeout')

    def test_return_drift_resets_stability_window(self):
        zero = (0., 0., 0.)
        takeoff = (self.origin[0], self.origin[1], self.origin[2]-1.)
        end = self.geometry.target_ned_m(self.origin)
        returned = self.geometry.post_pwm_target_ned_m(self.origin)
        self.mission.tick(0., self.origin, zero, flight_healthy=True)
        self.mission.tick(1., takeoff, zero, flight_healthy=True)
        self.mission.tick(2., end, zero, flight_healthy=True)
        self.mission.tick(4., end, zero, flight_healthy=True)
        self.mission.action_complete(True, 5.5)
        self.mission.tick(11., returned, zero, flight_healthy=True)
        drifted = (returned[0]-.2, returned[1], returned[2])
        self.assertIsNone(self.mission.tick(12., drifted, zero, flight_healthy=True)[1])
        self.assertEqual(self.mission.phase, 'RETURN_TRANSLATE')
        self.mission.tick(12.5, returned, zero, flight_healthy=True)
        self.assertIsNone(self.mission.tick(13., returned, zero, flight_healthy=True)[1])
        self.assertEqual(self.mission.tick(14.5, returned, zero, flight_healthy=True)[1], 'land')

    def test_wait_for_b_handshake_align_then_depart(self):
        geometry = load_action_geometry(ROOT/'config/a_action_wait_b.yaml')
        mission = AActionMission(geometry)
        mission.start(self.origin)
        zero = (0., 0., 0.)
        takeoff = (self.origin[0], self.origin[1], self.origin[2]-1.)
        end = geometry.target_ned_m(self.origin)
        returned = geometry.post_pwm_target_ned_m(self.origin)
        mission.tick(0., self.origin, zero, flight_healthy=True)
        mission.tick(1., takeoff, zero, flight_healthy=True)
        mission.tick(2., end, zero, flight_healthy=True)
        cmd, act = mission.tick(4., end, zero, flight_healthy=True)
        self.assertEqual(mission.phase, 'WAIT_B_ALIGN')
        self.assertIsNone(act)
        self.assertEqual(cmd, [0., 0., 0.])
        cmd, act = mission.tick(10., end, zero, flight_healthy=True, b_ready_for_pwm=False)
        self.assertEqual(mission.phase, 'WAIT_B_ALIGN')
        self.assertIsNone(act)
        cmd, act = mission.tick(10.5, end, zero, flight_healthy=True, b_ready_for_pwm=True)
        self.assertEqual(mission.phase, 'PWM_ACTION')
        self.assertEqual(act, 'open')
        mission.action_complete(True, 12.0)
        self.assertEqual(mission.phase, 'WAIT_B_DEPART')
        cmd, act = mission.tick(12.5, end, zero, flight_healthy=True, b_departed=False)
        self.assertEqual(mission.phase, 'WAIT_B_DEPART')
        self.assertIsNone(act)
        cmd, act = mission.tick(13.0, end, zero, flight_healthy=True, b_departed=True)
        self.assertEqual(mission.phase, 'RETURN_TRANSLATE')
        self.assertIsNone(act)
        mission.tick(19., returned, zero, flight_healthy=True)
        self.assertEqual(mission.phase, 'RETURN_SETTLE')
        self.assertEqual(mission.tick(21., returned, zero, flight_healthy=True)[1], 'land')

    def test_wait_for_b_timeout_aborts(self):
        geometry = load_action_geometry(ROOT/'config/a_action_wait_b.yaml')
        mission = AActionMission(geometry)
        mission.start(self.origin)
        zero = (0., 0., 0.)
        takeoff = (self.origin[0], self.origin[1], self.origin[2]-1.)
        end = geometry.target_ned_m(self.origin)
        mission.tick(0., self.origin, zero, flight_healthy=True)
        mission.tick(1., takeoff, zero, flight_healthy=True)
        mission.tick(2., end, zero, flight_healthy=True)
        mission.tick(4., end, zero, flight_healthy=True)
        self.assertEqual(mission.phase, 'WAIT_B_ALIGN')
        cmd, act = mission.tick(39.1, end, zero, flight_healthy=True, b_ready_for_pwm=False)
        self.assertIsNone(cmd)
        self.assertEqual(act, 'land')
        self.assertEqual(mission.failure_reason, 'WAIT_B_ALIGN timeout')


if __name__ == '__main__':
    unittest.main()
