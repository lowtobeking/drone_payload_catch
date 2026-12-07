#!/usr/bin/env python3
"""Unit tests for Stage 5/6 real-flight toolchain (presets, solo/dual analyzers, figure generator)."""
from __future__ import annotations

import json
import subprocess
import sys
import tempfile
from pathlib import Path

TOOLS_DIR = Path(__file__).resolve().parent
ROOT_DIR = TOOLS_DIR.parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import paper_flight_presets as presets
import analyze_solo_flight as solo
import analyze_dual_experiments as dual
import make_real_paper_figures as figs


def test_presets_and_roles() -> None:
    assert "s6_b_solo_catch" in presets.PRESETS
    assert "s7_a_solo_mass_id" in presets.PRESETS
    assert "s8_full_proposed" in presets.PRESETS
    assert "s8_ext3_fixed_pid" in presets.PRESETS
    assert "s9_loss_20pct" in presets.PRESETS

    p_b = presets.resolve_preset_params("s6_b_solo_catch", "b")
    assert p_b["deployment_role"] == "b"
    assert p_b["net_lever_arm_ned"] == "[0.0, 0.0, -0.27]"
    assert p_b["a_dive"] == "1.6"
    assert p_b["b_require_battery"] == "false"
    assert p_b["a_require_battery"] == "true"
    assert p_b["telemetry_bridge_enable"] == "false"

    p_a = presets.resolve_preset_params("s8_full_delayed_200ms", "a", extra_drop_prob=0.15)
    assert p_a["telemetry_local_host"] == "192.168.1.101"
    assert p_a["telemetry_peer_host"] == "192.168.1.103"
    assert p_a["telemetry_inject_delay_s"] == "0.20"
    assert p_a["telemetry_inject_drop_prob"] == "0.150"
    assert p_a["keepout_mode"] == "ellipsoid_cbf"
    assert p_a["servo_delay_mean_s"] == "0.8106"
    assert p_a["sigma_tau_servo"] == "0.0504"

    # Role guard must block running S6 solo-B preset on role A
    try:
        presets.resolve_preset_params("s6_b_solo_catch", "a")
        raise AssertionError("Expected ValueError for invalid role on s6_b_solo_catch")
    except ValueError:
        pass

    cmd = presets.build_launch_command(p_a)
    assert cmd[:4] == ["ros2", "launch", "payload_catch", "catch_real_launch.py"]
    assert any(x == "paper_mode:=true" for x in cmd)
    assert "/drone_a/mass_estimate" in presets.bag_topics_for_role("a")
    assert "/payload/caught" in presets.bag_topics_for_role("b")


def test_solo_analyzers_mock() -> None:
    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td)
        b_csv = solo.generate_mock_b_catch_csv(tmp / "b.csv")
        b_rep = solo.analyze_b_catch_rows(solo._read_csv_rows(b_csv))
        assert b_rep["n_trials"] == 3
        assert b_rep["dod_pass"] is True
        assert all(t["z_b_min_m"] >= 0.80 for t in b_rep["trials"])
        assert "100g_ff" in b_rep["by_group"] and "300g_ff" in b_rep["by_group"]

        a_csv = solo.generate_mock_a_rls_csv(tmp / "a.csv")
        a_rep = solo.analyze_a_rls_rows(solo._read_csv_rows(a_csv))
        assert a_rep["n_trials"] == 3
        assert a_rep["dod_pass"] is True
        assert all(t["rls_err_0p5s_g"] < 20.0 for t in a_rep["trials"])
        assert all(t["overshoot_m"] < 0.10 for t in a_rep["trials"])
        assert all(t["forward_escape_ok"] for t in a_rep["trials"])


def test_dual_analyzer_and_wilson_ci() -> None:
    lo, hi = dual.wilson_ci95(9, 10)
    assert 0.55 < lo < 0.90 < hi < 1.0
    assert abs(dual.rayleigh_r95(0.10) - 0.24477) < 1e-3

    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td)
        d_csv = dual.generate_mock_dual_csv(tmp / "dual.csv")
        with d_csv.open("r", encoding="utf-8", newline="") as f:
            import csv
            rows = list(csv.DictReader(f))
        rep = dual.analyze_dual_trials(rows, net_radius_m=0.25)
        assert rep["n_total_trials"] > 80
        assert "Full_Proposed@d200ms" in rep["by_method_delay"]
        assert "Ext3_FixedPID@d200ms" in rep["by_method_delay"]
        assert rep["by_method_delay"]["Full_Proposed@d200ms"]["catch_rate"] > rep["by_method_delay"]["Ext3_FixedPID@d200ms"]["catch_rate"]
        assert set(rep["by_blind_mass"].keys()) == {"100g", "200g", "300g"}
        assert "drop20pct_K5" in rep["by_packet_loss"] and "drop20pct_K1" in rep["by_packet_loss"]


def test_figure_generator_mock() -> None:
    with tempfile.TemporaryDirectory() as td:
        out_dir = Path(td) / "figs"
        rc = figs.main(["--mock", "--out-dir", str(out_dir)])
        assert rc == 0
        expected = [
            "fig_real_fig3_calib.png",
            "fig_real_fig3_calib.pdf",
            "fig_real_fig4_ablation.png",
            "fig_real_fig4_ablation.pdf",
            "fig_real_fig5_mass_catch.png",
            "fig_real_fig5_mass_catch.pdf",
            "fig_real_fig6_landing_rice.png",
            "fig_real_fig6_landing_rice.pdf",
        ]
        for name in expected:
            p = out_dir / name
            assert p.exists() and p.stat().st_size > 1024, f"Missing or tiny output: {p}"


def test_shell_launcher_dry_run() -> None:
    proc = subprocess.run(
        ["bash", str(TOOLS_DIR / "run_paper_flight.sh"), "--preset", "s6_b_solo_catch", "--role", "b", "--dry-run"],
        cwd=str(ROOT_DIR),
        capture_output=True,
        text=True,
        check=False,
    )
    if proc.returncode != 0:
        # On native Windows without bash in PATH, skip shell invocation test gracefully
        if "not recognized" in proc.stderr or proc.returncode == 127:
            return
        raise AssertionError(f"run_paper_flight.sh --dry-run failed: {proc.stderr}")
    assert "DRY-RUN" in proc.stdout
    assert "catch_real_launch.py" in proc.stdout


def main() -> int:
    test_presets_and_roles()
    test_solo_analyzers_mock()
    test_dual_analyzer_and_wilson_ci()
    test_figure_generator_mock()
    test_shell_launcher_dry_run()
    print("test_real_flight_toolchain: PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
