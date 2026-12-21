"""Monotonic cargo captain status, independent of ROS and Gazebo."""


def advance_captain_status(
    needed: int, onboard: int, *, boarded: bool, recovered: bool
) -> tuple[int, int]:
    """Advance at most one state per traffic telemetry publication.

    The planner reports completed transfers only. A just-boarded ship is
    deliberately published as (1, 1) once before its requirement is cleared.
    Duplicate or stale events cannot take a ship back to an earlier state.
    """
    state = (needed, onboard)
    if state == (1, 0):
        return (1, 1) if boarded else state
    if state == (1, 1):
        return (0, 1)
    if state == (0, 1):
        return (0, 0) if recovered else state
    if state == (0, 0):
        return state
    raise ValueError(f"Invalid captain state: {state}")
