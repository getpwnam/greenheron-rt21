"""Observe one expected move from fresh controller headings, without I/O."""

from __future__ import annotations

import math
import time
from enum import Enum
from typing import Literal


class MoveState(Enum):
    WAITING = "Waiting for change"
    APPROACHING = "Approaching"
    MOVING_AWAY = "Moving away"
    SUSPECTED_STALL = "Suspected stall"
    ARRIVED = "Within tolerance"


def _finite(value: float) -> bool:
    return type(value) in (int, float) and math.isfinite(value)


class MovementWatchdog:
    """One expected move. Discard on loss of telemetry or a change of target."""

    def __init__(
        self,
        *,
        axis: Literal["az", "el"],
        target_deg: float,
        timeout_s: float,
        tolerance_deg: float,
    ) -> None:
        if axis not in ("az", "el"):
            raise ValueError("axis must be az or el")
        self._axis = axis
        self._validate_heading(target_deg)
        if not _finite(timeout_s) or timeout_s <= 0:
            raise ValueError("timeout must be finite and positive")
        if not _finite(tolerance_deg) or not 0 <= tolerance_deg < 180:
            raise ValueError("tolerance must be at least 0 and less than 180 degrees")
        self._target = target_deg
        self._timeout = timeout_s
        self._tolerance = tolerance_deg
        self._previous: float | None = None
        self._last_sample: float | None = None
        self._changed_at = 0.0
        self._state = MoveState.WAITING

    def _validate_heading(self, degrees: float) -> None:
        minimum = 0 if self._axis == "az" else -99
        if not _finite(degrees) or not minimum <= degrees <= 359.9:
            raise ValueError(f"{self._axis} heading must be {minimum} to 359.9 degrees")

    def _distance(self, degrees: float) -> float:
        delta = abs(degrees - self._target)
        return min(delta, 360 - delta) if self._axis == "az" else delta

    @property
    def state(self) -> MoveState:
        """Last observation, not a freshness or physical motion guarantee."""
        return self._state

    def observe(self, heading_deg: float, *, now: float | None = None) -> MoveState:
        """Supply a fresh reading and optionally its monotonic timestamp in seconds."""
        self._validate_heading(heading_deg)
        if now is None:
            now = time.monotonic()
        if not _finite(now) or (self._last_sample is not None and now < self._last_sample):
            raise ValueError("sample times must be finite and nondecreasing")
        self._last_sample = now
        if self._state is MoveState.ARRIVED:
            return self._state

        previous = self._previous
        distance = self._distance(heading_deg)
        if distance <= self._tolerance + 1e-9:
            self._state = MoveState.ARRIVED
        elif previous != heading_deg:
            self._changed_at = now
            if previous is not None:
                prior_distance = self._distance(previous)
                if math.isclose(distance, prior_distance, abs_tol=1e-9):
                    self._state = MoveState.WAITING
                elif distance < prior_distance:
                    self._state = MoveState.APPROACHING
                else:
                    self._state = MoveState.MOVING_AWAY
        elif now - self._changed_at >= self._timeout:
            self._state = MoveState.SUSPECTED_STALL
        else:
            self._state = MoveState.WAITING
        self._previous = heading_deg
        return self._state
