from pathlib import Path

root = Path("/home/caolihao/drone_payload_catch")
mission = root / "payload_catch/a_action_mission.py"
tests = root / "tools/test_a_action_mission.py"
source = mission.read_text(encoding="utf-8")
old = "        xy = ([0., 0.] if self.phase == 'TAKEOFF' else\n              [1.0*error[0], 1.0*error[1]])\n"
new = "        xy = [1.0*error[0], 1.0*error[1]]\n"
if source.count(old) != 1:
    raise ValueError("takeoff XY block mismatch")
test_source = tests.read_text(encoding="utf-8")
test_old = '''        command, action = self.mission.tick(1., nearby, (0., 0., 0.), flight_healthy=True)
        self.assertEqual(command[:2], [0., 0.])
        self.assertIsNone(action)
'''
test_new = '''        command, action = self.mission.tick(1., nearby, (0., 0., 0.), flight_healthy=True)
        self.assertLess(command[0], 0.)
        self.assertAlmostEqual(command[1], 0.)
        self.assertIsNone(action)
'''
if test_source.count(test_old) != 1:
    raise ValueError("takeoff XY test block mismatch")
mission.write_text(source.replace(old, new, 1), encoding="utf-8", newline="\n")
tests.write_text(test_source.replace(test_old, test_new, 1), encoding="utf-8", newline="\n")
