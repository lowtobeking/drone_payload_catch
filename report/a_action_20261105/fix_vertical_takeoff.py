from pathlib import Path

root = Path("/home/caolihao/drone_payload_catch")
replacements = {
    "payload_catch/a_action_mission.py": [
        ("        xy_dist = math.hypot(*error[:2])\n",
         "        xy_dist = math.hypot(*error[:2])\n"
         "        if self.phase == 'TAKEOFF' and xy_dist > g.waypoint_xy_tolerance_m:\n"
         "            return self._abort('horizontal drift during vertical takeoff')\n"),
        ("        xy = [1.0*error[0], 1.0*error[1]]\n",
         "        xy = ([0., 0.] if self.phase == 'TAKEOFF' else\n"
         "              [1.0*error[0], 1.0*error[1]])\n"),
        ("raise ValueError('invalid PX4 start position')",
         "raise ValueError('invalid mocap start position')"),
    ],
    "config/a_action_solo.yaml": [
        ("# A-only empty-claw action relative to the PX4 position at operator start.",
         "# A-only empty-claw action relative to converted planeA position at operator start."),
    ],
    "tools/test_a_action_mission.py": [
        ("    def test_health_loss_requests_land_without_pwm(self):\n",
         "    def test_takeoff_commands_vertical_only_and_aborts_on_drift(self):\n"
         "        command, action = self.mission.tick(0., self.origin, (0., 0., 0.), flight_healthy=True)\n"
         "        self.assertEqual(command[:2], [0., 0.])\n"
         "        self.assertIsNone(action)\n"
         "        nearby = (self.origin[0] + .1, self.origin[1], self.origin[2] - .2)\n"
         "        command, action = self.mission.tick(1., nearby, (0., 0., 0.), flight_healthy=True)\n"
         "        self.assertEqual(command[:2], [0., 0.])\n"
         "        self.assertIsNone(action)\n"
         "        drifting = (self.origin[0] + .16, self.origin[1], self.origin[2] - .3)\n"
         "        command, action = self.mission.tick(2., drifting, (0., 0., 0.), flight_healthy=True)\n"
         "        self.assertIsNone(command)\n"
         "        self.assertEqual(action, 'land')\n"
         "        self.assertEqual(self.mission.failure_reason, 'horizontal drift during vertical takeoff')\n\n"
         "    def test_health_loss_requests_land_without_pwm(self):\n"),
    ],
}
changes = []
for rel, edits in replacements.items():
    path = root / rel
    content = path.read_text(encoding="utf-8")
    for old, new in edits:
        if content.count(old) != 1:
            raise ValueError(f"expected one match in {rel}: {old[:60]!r}")
        content = content.replace(old, new, 1)
    changes.append((path, content))
for path, content in changes:
    path.write_text(content, encoding="utf-8", newline="\n")
    print(path.relative_to(root))
