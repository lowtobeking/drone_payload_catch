"""ROS-free coordination helpers for staggered A-then-B takeoff and follow."""
import math


A_ABORT_SUPERVISOR_PHASES = frozenset({
    "LAND",
    "CANCELLED",
    "MANUAL",
    "KILL",
    "DONE",
    "FAILED",
})

A_ACTIVE_MISSION_PHASES = frozenset({
    "TAKEOFF",
    "TRANSLATE",
    "SETTLE",
    "WAIT_B_ALIGN",
})


def _valid_vec3(vec):
    return (
        isinstance(vec, (list, tuple))
        and len(vec) == 3
        and all(type(x) in (int, float) and math.isfinite(x) for x in vec)
    )


def check_ab_takeoff_clearance(a_pos_ned, b_pos_ned, *, min_xy_gap_m=0.80):
    """Verify A and B are separated horizontally before coordinated takeoff."""
    if not _valid_vec3(a_pos_ned) or not _valid_vec3(b_pos_ned):
        return False, "invalid A or B mocap position"
    if not math.isfinite(min_xy_gap_m) or min_xy_gap_m < 0.0:
        raise ValueError("min_xy_gap_m must be finite and non-negative")
    xy_gap = math.hypot(a_pos_ned[0] - b_pos_ned[0], a_pos_ned[1] - b_pos_ned[1])
    if xy_gap < min_xy_gap_m:
        return (
            False,
            f"initial XY gap {xy_gap:.2f} m < min_xy_gap_m {min_xy_gap_m:.2f} m",
        )
    return True, f"initial XY gap {xy_gap:.2f} m OK"


def is_a_failed_state(a_state_data):
    """Return True if A supervisor entered a terminal or abort phase."""
    if not isinstance(a_state_data, dict):
        return False
    return a_state_data.get("phase") in A_ABORT_SUPERVISOR_PHASES


def should_trigger_b_takeoff(
    a_task_data,
    a_origin_ned,
    a_pos_ned,
    *,
    trigger_height_m=0.40,
):
    """Decide whether A has climbed enough after takeoff to trigger B takeoff.

    Returns (status, reason):
      - (True, reason): safe and ready to trigger B start now.
      - (False, reason): keep waiting for A takeoff/climb.
      - (None, reason): A aborted/landed; stop waiting and do not start B.
    """
    if not math.isfinite(trigger_height_m) or trigger_height_m < 0.15:
        raise ValueError("trigger_height_m must be >= 0.15 m")
    if not isinstance(a_task_data, dict):
        return False, "waiting for A task status"
    phase = a_task_data.get("phase")
    if phase in ("ABORT", "LAND_REQUESTED"):
        return None, f"A task entered {phase}"
    if a_task_data.get("healthy") is not True:
        return False, "A task not healthy yet"
    if phase not in A_ACTIVE_MISSION_PHASES:
        return False, f"A task phase is {phase}"
    if not _valid_vec3(a_origin_ned) or not _valid_vec3(a_pos_ned):
        return False, "waiting for valid A origin and mocap position"
    height_m = float(a_origin_ned[2]) - float(a_pos_ned[2])
    if height_m < trigger_height_m:
        return False, f"A climbed {height_m:.2f} m < {trigger_height_m:.2f} m"
    return True, f"A in {phase} at {height_m:.2f} m (>= {trigger_height_m:.2f} m)"
