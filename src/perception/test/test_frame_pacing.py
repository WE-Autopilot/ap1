"""Unit tests for shared vision frame pacing and periodic stats helpers."""
import time

import pytest

from ap1_perception.frame_pacing import FramePacer, FrameStats, should_process

STEPS = ('convert', 'model', 'publish')


def run_rate_cap(stamps, rate_hz=10.0):
    """Feed stamps through should_process; return which were processed."""
    last = None
    processed = []
    for stamp in stamps:
        keep = should_process(stamp, last, 1.0 / rate_hz)
        if keep:
            last = stamp
        processed.append(keep)
    return processed


def test_rate_cap_20hz_camera_keeps_every_other_frame():
    stamps = [i * 0.05 for i in range(10)]
    assert run_rate_cap(stamps) == [True, False] * 5


def test_rate_cap_10hz_camera_keeps_every_frame():
    # The 0.9 slack: frames exactly one period apart (or slightly early) are all kept
    stamps = [i * 0.1 for i in range(10)]
    assert all(run_rate_cap(stamps))
    assert all(run_rate_cap([0.0, 0.095, 0.19]))


def test_rate_cap_stamp_jumping_back_resets():
    # A bag played with --loop restarts its stamps: the first frame after the jump is
    # processed, and the cap then counts from it
    stamps = [100.0, 100.05, 100.1, 0.0, 0.05, 0.1]
    assert run_rate_cap(stamps) == [True, False, True, True, False, True]


def test_rate_cap_ignores_wall_clock(monkeypatch):
    # Decided from stamps alone: the same stamps give the same result however fast
    # they're fed, and the system clock is never read
    stamps = [i * 0.05 for i in range(20)]
    expected = run_rate_cap(stamps)

    def no_clock():
        raise AssertionError('should_process read the system clock')

    for name in ('time', 'monotonic', 'perf_counter'):
        monkeypatch.setattr(time, name, no_clock)
    assert run_rate_cap(stamps) == expected


def test_frame_stats_idle_returns_none():
    stats = FrameStats()
    assert stats.format_and_reset(STEPS) is None


def test_frame_stats_counts_missed_skipped_processed_and_resets(monkeypatch):
    now = [100.0]
    monkeypatch.setattr(time, 'perf_counter', lambda: now[0])

    stats = FrameStats()
    # 20 Hz camera (0.05 s period): frames at 0.00, 0.05, then a gap to 0.20 (2 missed)
    stats.record_received(0.00)
    stats.record_processed({'convert': 0.002, 'model': 0.020, 'publish': 0.003})
    stats.add_busy(0.025)

    stats.record_received(0.05)
    stats.record_skipped()
    stats.add_busy(0.001)

    stats.record_received(0.20)
    stats.record_processed({'convert': 0.004, 'model': 0.030, 'publish': 0.001})
    stats.add_busy(0.035)

    now[0] = 110.0  # 10.0 s elapsed
    line = stats.format_and_reset(STEPS)
    assert line is not None
    assert 'last 10.0 s: received 3 (missed 2, skipped 1), processed 2' in line
    # Averages over 2 processed frames: convert 3 ms, model 25 ms, publish 2 ms = 30 ms/frame
    assert 'convert 3, model 25, publish 2 = 30 ms/frame' in line
    # Total busy = 0.061 s over 10.0 s = 0.61% -> rounds to 1%
    assert 'busy 1%' in line

    # Counters reset after formatting
    assert stats.format_and_reset(STEPS) is None


def test_frame_stats_ignores_backward_stamp_jump():
    stats = FrameStats()
    stats.record_received(10.0)
    stats.record_received(10.1)
    # Bag --loop restarts to 0.0: should not count as missed frames
    stats.record_received(0.0)
    stats.record_received(0.1)
    line = stats.format_and_reset(STEPS)
    assert line is not None
    assert 'received 4 (missed 0, skipped 0)' in line


@pytest.mark.parametrize('rate_hz', [0.0, -5.0])
def test_frame_pacer_rejects_non_positive_rate(rate_hz):
    with pytest.raises(ValueError, match='rate_hz'):
        FramePacer(rate_hz)


def test_frame_pacer_on_frame_caps_rate_and_tracks_stats():
    pacer = FramePacer(rate_hz=10.0)
    ran_stamps = []

    def process(stamp):
        ran_stamps.append(stamp)
        return {'convert': 0.001, 'model': 0.010, 'publish': 0.002}

    results = [pacer.on_frame(s, lambda s=s: process(s)) for s in (0.0, 0.05, 0.10, 0.15)]
    assert results == [True, False, True, False]
    assert ran_stamps == [0.0, 0.10]

    line = pacer.format_and_reset(STEPS)
    assert line is not None
    assert 'received 4 (missed 0, skipped 2), processed 2' in line
    assert 'convert 1, model 10, publish 2 = 13 ms/frame' in line
    assert pacer.format_and_reset(STEPS) is None
