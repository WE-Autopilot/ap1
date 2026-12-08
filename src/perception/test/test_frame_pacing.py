"""Unit tests for shared vision frame pacing and periodic stats helpers."""
import time

from ap1_perception.frame_pacing import FrameStats, should_process


def test_frame_stats_idle_returns_none():
    stats = FrameStats()
    assert stats.format_and_reset() is None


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
    line = stats.format_and_reset(('convert', 'model', 'publish'))
    assert line is not None
    assert 'last 10.0 s: received 3 (missed 2, skipped 1), processed 2' in line
    # Averages over 2 processed frames: convert 3 ms, model 25 ms, publish 2 ms = 30 ms/frame
    assert 'convert 3, model 25, publish 2 = 30 ms/frame' in line
    # Total busy = 0.061 s over 10.0 s = 0.61% -> rounds to 1%
    assert 'busy 1%' in line

    # Counters reset after formatting
    assert stats.format_and_reset() is None


def test_frame_stats_ignores_backward_stamp_jump():
    stats = FrameStats()
    stats.record_received(10.0)
    stats.record_received(10.1)
    # Bag --loop restarts to 0.0: should not count as missed frames
    stats.record_received(0.0)
    stats.record_received(0.1)
    line = stats.format_and_reset()
    assert line is not None
    assert 'received 4 (missed 0, skipped 0)' in line


def test_should_process_handles_20hz_and_loop_restart():
    stamps = [0.0, 0.05, 0.10, 0.15, 0.0, 0.05, 0.10]
    last = None
    kept = []
    for s in stamps:
        ok = should_process(s, last, 0.1)
        if ok:
            last = s
        kept.append(ok)
    assert kept == [True, False, True, False, True, False, True]
