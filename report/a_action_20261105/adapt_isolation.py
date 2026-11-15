from pathlib import Path

root = Path("tools")
py = (root / "run_a_solo_isolated.py").read_text(encoding="utf-8")
py = py.replace("run_a_solo_isolated.sh", "run_a_action_isolated.sh")
py = py.replace("a_solo_validation_20261019", "a_action_20261105/ros")
py = py.replace("A_SOLO_ISOLATED_PID", "A_ACTION_ISOLATED_PID")
(root / "run_a_action_isolated.py").write_text(py, encoding="utf-8")
sh = (root / "run_a_solo_isolated.sh").read_text(encoding="utf-8")
sh = sh.replace("check_a_solo_ros.py", "check_a_action_ros.py")
(root / "run_a_action_isolated.sh").write_text(sh, encoding="utf-8")
