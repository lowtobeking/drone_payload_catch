from pathlib import Path

path = Path("/home/caolihao/drone_payload_catch/tools/test_a_action_mission.py")
source = path.read_text(encoding="utf-8")
old = '''    def test_old_solo_boundary_allows_position_outside_action_corridor(self):
        command, action = self.mission.tick(0., (self.origin[0]+.5, self.origin[1], self.origin[2]),
                                            (0., 0., 0.), flight_healthy=True)
        self.assertIsNotNone(command)
        self.assertIsNone(action)
        self.assertFalse(self.mission.action_sent)
'''
new = '''    def test_old_solo_boundary_allows_position_outside_action_corridor_after_takeoff(self):
        zero = (0., 0., 0.)
        self.mission.tick(0., self.origin, zero, flight_healthy=True)
        takeoff = (self.origin[0], self.origin[1], self.origin[2]-1.)
        self.mission.tick(1., takeoff, zero, flight_healthy=True)
        command, action = self.mission.tick(2., (self.origin[0]+.5, self.origin[1], takeoff[2]),
                                            zero, flight_healthy=True)
        self.assertIsNotNone(command)
        self.assertIsNone(action)
        self.assertFalse(self.mission.action_sent)
'''
if source.count(old) != 1:
    raise ValueError("expected old test block once")
path.write_text(source.replace(old, new, 1), encoding="utf-8", newline="\n")
