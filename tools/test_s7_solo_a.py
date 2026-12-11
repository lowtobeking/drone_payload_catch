#!/usr/bin/env python3
"""Offline unit tests for Stage 5 · S7 solo-A toolchain (zero ROS runtime dependency)."""
from __future__ import annotations

import json
import math
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools import analyze_solo_flight as asf
from tools import compute_aero_drop_offset as cado
from tools import extract_s7_bag_to_csv as ext7
from tools import fit_aero_table as fat


class TestS7SoloAToolchain(unittest.TestCase):
    def test_launch_and_node_safety_defaults(self):
        launch_src = (ROOT / 'launch' / 's7_solo_a_launch.py').read_text(encoding='utf-8')
        self.assertIn("'enable_servo_hw': 'false'", launch_src)
        self.assertIn("'auto_arm': 'false'", launch_src)
        self.assertIn("'land_on_offboard_exit': 'true'", launch_src)
        self.assertIn("'require_battery': True", launch_src)
        self.assertIn("executable='release_guard'", launch_src)
        self.assertIn("executable='payload_servo'", launch_src)
        self.assertIn("executable='safety_supervisor'", launch_src)

        node_src = (ROOT / 'payload_catch' / 's7_solo_a_node.py').read_text(encoding='utf-8')
        self.assertIn("'/payload/release_at'", node_src)
        self.assertIn('publish_release_permit', node_src)
        self.assertIn('RLSMassEstimator', node_src)
        self.assertIn('weight_loss_ff_accel_ned', node_src)
        # Ensure S7 node never bypasses release_guard to publish authorized_release directly
        self.assertNotIn("create_publisher(String, '/payload/authorized_release'", node_src)

    def test_extract_s7_records_and_analyze_pipeline(self):
        samples = []
        t0 = 1000.0
        for i in range(60):
            dt = i * 0.05  # 20 Hz, 3.0 s
            released = dt >= 1.5
            m_hat = 0.191 if dt >= 0.4 else 0.200
            z_ned = -1.20 if not released else (-1.24 if dt < 1.8 else -1.20)
            pitch_deg = -4.5 if (released and dt < 2.2) else -0.2
            snap = (
                {'source': 'servo_action_complete', 'x_ned': 0.1, 'y_ned': -0.05, 'z_ned': -1.20, 'vx_ned': 0.6, 'vy_ned': 0.0, 'vz_ned': 0.0, 'm_hat_kg': 0.191}
                if released else None
            )
            samples.append((
                t0 + dt,
                {
                    'phase': 'ESCAPE' if released else 'HOVER_READY',
                    'alt_m': -z_ned,
                    'z_ned': z_ned,
                    'vx_ned': 0.6 if released else 0.0,
                    'vy_ned': 0.0,
                    'vz_ned': 0.0,
                    'roll_deg': 0.3,
                    'pitch_deg': pitch_deg,
                    'thrust_u': 0.493,
                    'hover_thr_est': 0.491,
                    'm_hat_kg': m_hat,
                    'released': released,
                    'release_snapshot': snap,
                },
            ))

        rows, summary = ext7.extract_s7_records(
            samples, mass_g=191.0, ff_enabled=1, trial_id='s7_unit_191g'
        )
        self.assertEqual(len(rows), 60)
        self.assertAlmostEqual(summary['hover_thrust_u_median'], 0.493, places=3)
        self.assertIsNotNone(summary['release_snapshot'])
        self.assertAlmostEqual(summary['release_snapshot']['vx_ned'], 0.6, places=3)

        with tempfile.TemporaryDirectory() as td:
            csv_path = Path(td) / 's7_test.csv'
            ext7.write_csv(rows, csv_path)
            parsed_rows = asf._read_csv_rows(csv_path)
            rep = asf.analyze_a_rls_rows(parsed_rows)
            self.assertTrue(rep['dod_pass'], f'Expected DoD pass, got {json.dumps(rep)}')
            self.assertEqual(rep['n_trials'], 1)
            self.assertLess(rep['trials'][0]['rls_err_0p5s_g'], 20.0)
            self.assertLess(rep['trials'][0]['overshoot_m'], 0.10)
            self.assertTrue(rep['trials'][0]['forward_escape_ok'])

    def test_run_s7_trial_script_dry_run_syntax(self):
        script = ROOT / 'tools' / 'run_s7_trial.sh'
        self.assertTrue(script.is_file())
        text = script.read_text(encoding='utf-8')
        self.assertIn('ENABLE_SERVO="false"', text)
        self.assertIn('AUTO_ARM="false"', text)
        self.assertIn('s7_solo_a_launch.py', text)
        self.assertIn('extract_s7_bag_to_csv.py', text)

    def test_signed_aero_offset_and_first_touchdown_fit(self):
        # 1) Verify lab world_to_local transform: x_ned=y_mocap, y_ned=x_mocap, z_ned=-z_mocap
        self.assertEqual(cado.mocap_to_ned((0.2, 0.5, 1.2)), (0.5, 0.2, -1.2))

        # 2) Simulate a 1.2m drop at vx=0.8 m/s with true aero drag dx=-0.04m, dy=+0.01m,
        #    followed by post-impact rolling on the mat (+0.07m extra in x) that must be ignored!
        drop_h = 1.20
        t_fall = (2.0 * drop_h / cado.G) ** 0.5
        traj = []
        for i in range(10):  # pre-release hover
            traj.append((i * 0.02, 0.0, 0.0, -1.25))
        for i in range(1, 26):  # free-fall over ~0.5s
            dt = i * (t_fall / 25.0)
            z = -1.25 + 0.5 * cado.G * dt * dt
            x = (0.8 * dt) - 0.04 * (dt / t_fall)
            y = 0.01 * (dt / t_fall)
            traj.append((0.18 + dt, x, y, z))
        # Post-touchdown rolling on soft mat (must NOT corrupt touchdown x/y)
        x_td, y_td, z_td = traj[-1][1], traj[-1][2], traj[-1][3]
        t_td = traj[-1][0]
        for j in range(1, 15):
            traj.append((t_td + j * 0.02, x_td + 0.005 * j, y_td, z_td))

        td = cado.detect_first_touchdown(traj)
        self.assertAlmostEqual(td['x_land_ned'], x_td, places=2)
        self.assertAlmostEqual(td['y_land_ned'], y_td, places=2)

        rec = cado.compute_signed_aero_offset(
            a_pos_rel_ned=(0.0, 0.0, -1.37),
            a_vel_rel_ned=(0.8, 0.0, 0.0),
            land_pos_ned=(td['x_land_ned'], td['y_land_ned'], td['z_land_ned']),
            mass_g=97.0,
            payload_z_rel_ned=td['z_rel_ned'],
        )
        # Signed 2D vector must preserve negative sign in x (drag lag) and positive sign in y
        self.assertAlmostEqual(rec['dx_m'], -0.04, delta=0.015)
        self.assertAlmostEqual(rec['dy_m'], +0.01, delta=0.01)

        # 3) End-to-end check: append CSV rows and fit with fit_aero_table.py
        with tempfile.TemporaryDirectory() as td_dir:
            csv_p = Path(td_dir) / 'aero_samples.csv'
            for vx in (0.0, 0.6, 1.0):
                for m_g, c_mu in ((97.0, 0.06), (191.0, 0.03), (282.0, 0.02)):
                    r = cado.compute_signed_aero_offset(
                        a_pos_rel_ned=(0.0, 0.0, -1.32),
                        a_vel_rel_ned=(vx, 0.0, 0.0),
                        land_pos_ned=(vx * math.sqrt(2.0 * 1.2 / cado.G) - c_mu * vx + 0.01, -0.005, 0.0),
                        mass_g=m_g,
                        payload_z_rel_ned=-1.20,
                    )
                    cado.append_aero_sample(csv_p, r)
            samples = fat.load_drop_csv(csv_p)
            table, _ = fat.fit_aero_calibration(samples)
            self.assertAlmostEqual(table.static_bias_xy[0], 0.01, places=3)
            self.assertAlmostEqual(table.static_bias_xy[1], -0.005, places=3)
            self.assertAlmostEqual(table.mean_drift_xy(0.097, (1.0, 0.0))[0], -0.06 + 0.01, places=3)


if __name__ == '__main__':
    unittest.main()
