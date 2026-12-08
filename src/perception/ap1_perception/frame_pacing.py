"""Stamp-based rate capping and periodic stats shared by vision ROS 2 nodes.

Pure Python (no ROS dependency) so unit tests can exercise these helpers directly.
"""
import time
from collections import defaultdict
from collections.abc import Callable

# Seconds between stats log lines (DEBUG level)
STATS_PERIOD = 10.0


def should_process(stamp: float, last_processed: float | None, min_period: float) -> bool:
    """Rate cap: whether to process a frame stamped `stamp` (s, camera time).

    Skips frames stamped less than min_period after the last processed one. Camera stamps,
    not the system clock, so the same frames are kept on the car and on a bag played at
    any --rate. The 0.9 is slack for jitter, so a 10 Hz camera still gets every frame
    while a 20 Hz camera (the AP1 camera) gets every other one at 10 Hz. A stamp earlier
    than last_processed (a bag played with --loop jumping back) is processed and starts afresh.
    """
    if last_processed is None:
        return True
    gap = stamp - last_processed
    return gap < 0 or gap >= 0.9 * min_period


class FrameStats:
    """Tracks per-period frame counts, missed frames, step timings and busy share."""

    def __init__(self) -> None:
        # Camera timestamps, to count frames that never reached the node
        self._last_stamp: float | None = None
        self._frame_period: float | None = None  # smallest gap seen between camera frames

        # Counters for the stats log line (reset after each period)
        self._received = 0
        self._skipped = 0
        self._processed = 0
        self._missed = 0
        self._step_time: dict[str, float] = defaultdict(float)
        self._busy_time = 0.0
        self._stats_start = time.perf_counter()

    def record_received(self, stamp: float) -> None:
        """Record an incoming frame and count any frames missed before it."""
        self._received += 1
        if self._last_stamp is not None:
            gap = stamp - self._last_stamp
            if gap > 0:  # a bag played with --loop jumps back at each restart: ignore that
                self._frame_period = gap if self._frame_period is None else min(self._frame_period, gap)
                self._missed += max(round(gap / self._frame_period) - 1, 0)
        self._last_stamp = stamp

    def record_skipped(self) -> None:
        """Record a frame skipped by the rate cap."""
        self._skipped += 1

    def record_processed(self, steps: dict[str, float]) -> None:
        """Record one processed frame and its per-step durations (seconds)."""
        self._processed += 1
        for name, duration in steps.items():
            self._step_time[name] += duration

    def add_busy(self, duration: float) -> None:
        """Add callback execution time (seconds) to the current period's busy total."""
        self._busy_time += duration

    def format_and_reset(self, step_names: tuple[str, ...]) -> str | None:
        """Format the last period's summary line and reset counters, or return None if idle."""
        elapsed = time.perf_counter() - self._stats_start
        line = None
        if self._received:
            n = max(self._processed, 1)
            steps = {name: 1000 * self._step_time[name] / n for name in step_names}
            total = sum(steps.values())
            busy_pct = 100 * self._busy_time / elapsed if elapsed > 0 else 0.0
            line = (
                f"last {elapsed:.1f} s: received {self._received} "
                f"(missed {self._missed}, skipped {self._skipped}), "
                f"processed {self._processed} | "
                + ", ".join(f"{name} {ms:.0f}" for name, ms in steps.items())
                + f" = {total:.0f} ms/frame | busy {busy_pct:.0f}%"
            )
        self._received = self._skipped = self._processed = self._missed = 0
        self._step_time.clear()
        self._busy_time = 0.0
        self._stats_start = time.perf_counter()
        return line


class FramePacer:
    """Rate-caps incoming camera frames by timestamp and tracks per-period stats."""

    def __init__(self, rate_hz: float) -> None:
        if rate_hz <= 0:
            raise ValueError(f'rate_hz must be positive, got {rate_hz}')
        self._min_period = 1.0 / rate_hz
        self._last_processed: float | None = None
        self.stats = FrameStats()

    def on_frame(self, stamp: float, process_fn: Callable[[], dict[str, float]]) -> bool:
        """Process a frame stamped `stamp` (s) if the rate cap allows; return whether it ran.

        `process_fn` runs the node's work and returns a mapping of step name -> duration (s).
        """
        start = time.perf_counter()
        self.stats.record_received(stamp)
        ran = should_process(stamp, self._last_processed, self._min_period)
        if ran:
            self._last_processed = stamp
            self.stats.record_processed(process_fn())
        else:
            self.stats.record_skipped()
        self.stats.add_busy(time.perf_counter() - start)
        return ran

    def format_and_reset(self, step_names: tuple[str, ...]) -> str | None:
        """Format the last period's summary line and reset counters, or return None if idle."""
        return self.stats.format_and_reset(step_names)
