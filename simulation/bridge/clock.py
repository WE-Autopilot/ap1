"""
Pure-Python dual-mode synchronous simulation pacer.

- `realtime`: caps simulation speed at `max_rtf <= 1.0` (e.g., 1.0x real time)
  without catch-up bursts if a tick runs slow.
- `lockstep`: deterministic CI pacing with zero wall-clock sleeps.

Zero CARLA and zero ROS 2 imports.
"""

from __future__ import annotations

import math
import time
from typing import Callable

VALID_PACING_MODES = ("realtime", "lockstep")


class SyncPacer:
    """Dual-mode synchronous pacer for fixed-delta CARLA ticks."""

    def __init__(
        self,
        tick_s: float,
        mode: str = "realtime",
        max_rtf: float = 1.0,
        monotonic_fn: Callable[[], float] = time.monotonic,
        sleep_fn: Callable[[float], None] = time.sleep,
    ) -> None:
        if isinstance(tick_s, bool) or not isinstance(tick_s, (int, float)) or not math.isfinite(tick_s) or tick_s <= 0.0:
            raise ValueError(f"tick_s must be finite and > 0, got {tick_s!r}")
        if mode not in VALID_PACING_MODES:
            raise ValueError(f"mode must be one of {VALID_PACING_MODES}, got {mode!r}")
        if isinstance(max_rtf, bool) or not isinstance(max_rtf, (int, float)) or not math.isfinite(max_rtf) or max_rtf <= 0.0:
            raise ValueError(f"max_rtf must be finite and > 0, got {max_rtf!r}")

        self.tick_s = float(tick_s)
        self.mode = mode
        self.max_rtf = float(max_rtf)
        self._monotonic = monotonic_fn
        self._sleep = sleep_fn

        self._min_wall_dt = self.tick_s / self.max_rtf
        self._tick_count = 0
        self._next_tick_wall_s: float | None = None

    @property
    def tick_count(self) -> int:
        return self._tick_count

    @property
    def sim_time_s(self) -> float:
        return self._tick_count * self.tick_s

    def reset(self) -> None:
        self._tick_count = 0
        self._next_tick_wall_s = None

    def pace_tick(self) -> float:
        """
        Pace a single simulation tick and increment tick_count.

        Returns the sleep duration requested in seconds (always 0.0 in lockstep mode).
        """
        self._tick_count += 1
        if self.mode == "lockstep":
            return 0.0

        now = float(self._monotonic())
        if self._next_tick_wall_s is None:
            self._next_tick_wall_s = now + self._min_wall_dt
            return 0.0

        remaining = self._next_tick_wall_s - now
        if remaining > 0.0:
            self._sleep(remaining)
            self._next_tick_wall_s += self._min_wall_dt
            return remaining

        # Fell behind real-time target: do not sleep and do not burst to catch up.
        self._next_tick_wall_s = now + self._min_wall_dt
        return 0.0

    def effective_rtf(self, wall_elapsed_s: float) -> float:
        """Compute achieved real-time factor (sim_time / wall_time)."""
        if wall_elapsed_s <= 0.0 or not math.isfinite(wall_elapsed_s):
            return 0.0
        return self.sim_time_s / float(wall_elapsed_s)
