"""Pure navigation-phase and progress helpers (no ROS imports)."""
from dataclasses import dataclass
import math

INTERCEPT = "INTERCEPT_ASTERN"
ALIGN = "ALIGN"
DOCK = "DOCK"


def advance_phase(phase, rel_along, side_m, yaw_error_rad, speed_error, stage_distance):
    """Mandatory astern gate; final docking cannot start ahead of the cargo stern."""
    if phase == INTERCEPT:
        if rel_along <= -110.0 and 27.0 <= side_m <= 95.0 and stage_distance <= 55.0:
            return ALIGN
    elif phase == ALIGN:
        # Recover from a failed alignment by going astern again.
        if rel_along > -85.0 or side_m < 22.0 or side_m > 115.0 or rel_along < -310.0:
            return INTERCEPT
        if (-225.0 <= rel_along <= -105.0
                and 30.0 <= side_m <= 65.0
                and abs(yaw_error_rad) <= math.radians(20.0)
                and abs(speed_error) <= 2.0):
            return DOCK
    elif phase == DOCK:
        if not (17.5 <= side_m and -350.0 < rel_along < 35.0 and side_m < 115.0):
            return INTERCEPT
    return phase


@dataclass
class ProgressWatch:
    """Track meaningful progress in the current controller phase only."""
    phase: str = ""
    unit: str = ""
    best: float = math.inf
    changed_at: float = 0.0
    last_progress_at: float = 0.0

    def reset(self, now):
        self.phase = ""
        self.unit = ""
        self.best = math.inf
        self.changed_at = now
        self.last_progress_at = now

    def observe(self, phase, unit, value, now):
        if phase != self.phase or unit != self.unit:
            self.phase, self.unit = phase, unit
            self.best = math.inf
            self.changed_at = self.last_progress_at = now
        if value is None or not math.isfinite(value):
            return
        tolerance = 0.50 if unit == "s" else (2.0 if phase in (ALIGN, DOCK) else 8.0)
        if value <= self.best - tolerance:
            self.best = value
            self.last_progress_at = now

    def elapsed(self, now):
        return max(0.0, now - self.last_progress_at)
