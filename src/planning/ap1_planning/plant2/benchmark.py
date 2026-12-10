"""Latency benchmark for PlanT 2.0 Adapter + ONNX Runtime inference.

Runnable as a module::

    python3 -m ap1_planning.plant2.benchmark \\
      --model /opt/ap1/models/plant2.onnx \\
      --map-dir src/planning/test/fixtures/test_map_bundle \\
      --provider cuda --iters 200 --budget-ms 50.0

This module has zero ROS / ``rclpy`` imports.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import math
from pathlib import Path
import time
from typing import List, Optional, Sequence, Tuple, Union

import numpy as np

from ap1_planning.map import Lanelet2MapView
from ap1_planning.plant2.adapter import PlanT2InputAdapter
from ap1_planning.plant2.contracts import (
    AdapterConfig,
    PlanT2Spec,
    SE2Transform,
    SceneSnapshot,
    TrackedObject2D,
)
from ap1_planning.plant2.proposer import OnnxPlanT2Proposer


@dataclass(frozen=True)
class LatencyStats:
    """Percentile latency summary in milliseconds."""

    min_ms: float
    p50_ms: float
    p95_ms: float
    p99_ms: float
    max_ms: float


@dataclass(frozen=True)
class ObjectCountBenchmark:
    """Benchmark metrics for a specific dynamic object count."""

    object_count: int
    adapter: LatencyStats
    inference: LatencyStats
    combined: LatencyStats


@dataclass(frozen=True)
class BenchmarkReport:
    """Complete benchmark report across all tested object counts."""

    model_path: str
    map_dir: str
    backend: str
    iters: int
    budget_ms: float
    results: Tuple[ObjectCountBenchmark, ...]
    max_combined_p95_ms: float
    passed: bool


def _summarize_ms(samples: Sequence[float]) -> LatencyStats:
    arr = np.asarray(samples, dtype=np.float64)
    return LatencyStats(
        min_ms=float(np.min(arr)),
        p50_ms=float(np.percentile(arr, 50)),
        p95_ms=float(np.percentile(arr, 95)),
        p99_ms=float(np.percentile(arr, 99)),
        max_ms=float(np.max(arr)),
    )


def _derive_route_and_ego(
    map_view: Lanelet2MapView,
    config: AdapterConfig,
) -> Tuple[SE2Transform, np.ndarray, Tuple[int, ...]]:
    """Derive a valid ego pose and connected route centerline from any AP1 map."""
    drivable = []
    all_lanelets = list(map_view.map.laneletLayer)
    if not all_lanelets:
        raise ValueError("Lanelet2 map contains no lanelets.")

    for ll in all_lanelets:
        subtype = ll.attributes["subtype"] if "subtype" in ll.attributes else ""
        if subtype in config.drivable_lanelet_subtypes:
            drivable.append(ll)

    candidates = drivable if drivable else all_lanelets
    candidates.sort(key=lambda ll: int(ll.id))

    start_ll = candidates[0]
    visited = {int(start_ll.id)}
    route_ids: List[int] = [int(start_ll.id)]
    pts: List[Tuple[float, float]] = [(float(p.x), float(p.y)) for p in start_ll.centerline]

    # Greedily stitch connected successor lanelets so the route spans >= 30 m when available.
    while len(pts) >= 2:
        total_len = sum(
            math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
            for i in range(len(pts) - 1)
        )
        if total_len >= 30.0:
            break
        end_x, end_y = pts[-1]
        best_next = None
        best_dist = 1.0
        for ll in candidates:
            ll_id = int(ll.id)
            if ll_id in visited or len(ll.centerline) < 2:
                continue
            sx, sy = float(ll.centerline[0].x), float(ll.centerline[0].y)
            d = math.hypot(sx - end_x, sy - end_y)
            if d < best_dist:
                best_dist = d
                best_next = ll
        if best_next is None:
            break
        visited.add(int(best_next.id))
        route_ids.append(int(best_next.id))
        pts.extend((float(p.x), float(p.y)) for p in list(best_next.centerline)[1:])

    if len(pts) < 2:
        raise ValueError(f"Start lanelet {start_ll.id} has fewer than 2 centerline points.")

    x0, y0 = pts[0]
    x1, y1 = pts[1]
    ego_yaw = math.atan2(y1 - y0, x1 - x0)
    ego_to_map = SE2Transform(tx=x0, ty=y0, yaw_rad=ego_yaw)
    map_to_base = ego_to_map.inverse()
    return map_to_base, np.asarray(pts, dtype=np.float64), tuple(route_ids)


def _synthesize_objects(
    map_to_base: SE2Transform,
    count: int,
) -> Tuple[TrackedObject2D, ...]:
    """Synthesize ``count`` map-frame objects inside PlanT 2.0 perception range."""
    ego_pose = map_to_base.inverse()
    c = math.cos(ego_pose.yaw_rad)
    s = math.sin(ego_pose.yaw_rad)
    objs: List[TrackedObject2D] = []
    for i in range(count):
        fwd = 5.0 + 2.0 * i
        lat = 2.5 if (i % 2 == 0) else -2.5
        x_map = ego_pose.tx + c * fwd - s * lat
        y_map = ego_pose.ty + s * fwd + c * lat
        objs.append(
            TrackedObject2D(
                track_id=f"bench_{i}",
                class_name="pedestrian" if (i % 3 == 0) else "obstacle",
                x_m=x_map,
                y_m=y_map,
                yaw_rad=ego_pose.yaw_rad,
                width_m=0.8,
                length_m=1.0,
                speed_mps=0.0,
                confidence=0.95,
            )
        )
    return tuple(objs)


def run_benchmark(
    model_path: Union[str, Path],
    map_dir: Union[str, Path],
    *,
    provider: str = "auto",
    iters: int = 200,
    warmup_runs: int = 5,
    object_counts: Sequence[int] = (0, 5, 20),
    budget_ms: float = 50.0,
    spec: PlanT2Spec = PlanT2Spec(),
    config: AdapterConfig = AdapterConfig(),
) -> BenchmarkReport:
    """Measure Adapter, ONNX Inference, and Combined latency percentiles."""
    if iters < 1:
        raise ValueError(f"iters must be >= 1, got {iters}.")
    if not object_counts:
        raise ValueError("object_counts must be non-empty.")
    if not math.isfinite(budget_ms) or budget_ms <= 0.0:
        raise ValueError(f"budget_ms must be finite and > 0.0, got {budget_ms}.")

    map_view = Lanelet2MapView.from_directory(map_dir)
    adapter = PlanT2InputAdapter(map_view, spec=spec, config=config)
    proposer = OnnxPlanT2Proposer(
        model_path,
        execution_provider=provider,
        warmup_runs=warmup_runs,
        spec=spec,
    )

    map_to_base, route_centerline_map, route_lanelet_ids = _derive_route_and_ego(
        map_view, config
    )

    results: List[ObjectCountBenchmark] = []
    for n_objs in object_counts:
        if n_objs < 0:
            raise ValueError(f"object_count must be >= 0, got {n_objs}.")
        snapshot = SceneSnapshot(
            ref_stamp_ns=1_000_000_000,
            map_to_base=map_to_base,
            route_centerline_map=route_centerline_map,
            route_lanelet_ids=route_lanelet_ids,
            objects_map=_synthesize_objects(map_to_base, n_objs),
        )

        adapter_samples: List[float] = []
        inference_samples: List[float] = []
        combined_samples: List[float] = []

        for _ in range(iters):
            t0 = time.perf_counter()
            inputs = adapter.build_inputs(snapshot)
            adapter_ms = (time.perf_counter() - t0) * 1000.0

            proposal = proposer.propose(inputs)
            inference_ms = proposal.inference_latency_ms

            adapter_samples.append(adapter_ms)
            inference_samples.append(inference_ms)
            combined_samples.append(adapter_ms + inference_ms)

        results.append(
            ObjectCountBenchmark(
                object_count=int(n_objs),
                adapter=_summarize_ms(adapter_samples),
                inference=_summarize_ms(inference_samples),
                combined=_summarize_ms(combined_samples),
            )
        )

    max_p95 = max(r.combined.p95_ms for r in results)
    return BenchmarkReport(
        model_path=str(model_path),
        map_dir=str(map_dir),
        backend=proposer.backend_name,
        iters=iters,
        budget_ms=budget_ms,
        results=tuple(results),
        max_combined_p95_ms=max_p95,
        passed=max_p95 <= budget_ms,
    )


def _format_report(report: BenchmarkReport) -> str:
    lines = [
        f"PlanT 2.0 Latency Benchmark ({report.backend}, iters={report.iters}, budget={report.budget_ms:.1f} ms)",
        f"  Model:   {report.model_path}",
        f"  Map dir: {report.map_dir}",
        "",
        f"{'N_objs':>6} | {'Stage':<10} | {'min':>7} | {'p50':>7} | {'p95':>7} | {'p99':>7} | {'max':>7}",
        "-" * 68,
    ]
    for r in report.results:
        for stage, st in (
            ("Adapter", r.adapter),
            ("Inference", r.inference),
            ("Combined", r.combined),
        ):
            lines.append(
                f"{r.object_count:>6} | {stage:<10} | "
                f"{st.min_ms:>7.2f} | {st.p50_ms:>7.2f} | {st.p95_ms:>7.2f} | "
                f"{st.p99_ms:>7.2f} | {st.max_ms:>7.2f}"
            )
        lines.append("-" * 68)
    status = "PASS" if report.passed else "FAIL"
    lines.append(
        f"Result: {status} (max combined p95 = {report.max_combined_p95_ms:.2f} ms, "
        f"budget = {report.budget_ms:.2f} ms)"
    )
    return "\n".join(lines)


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", required=True, help="Path to PlanT 2.0 .onnx model.")
    parser.add_argument("--map-dir", required=True, help="Path to AP1 Lanelet2 map bundle.")
    parser.add_argument(
        "--provider",
        default="auto",
        choices=("auto", "cuda", "cpu"),
        help="ONNX Runtime execution provider policy.",
    )
    parser.add_argument("--iters", type=int, default=200, help="Iterations per object count.")
    parser.add_argument("--warmup-runs", type=int, default=5, help="Warmup runs before timing.")
    parser.add_argument(
        "--object-counts",
        type=int,
        nargs="+",
        default=[0, 5, 20],
        help="Dynamic object counts to benchmark.",
    )
    parser.add_argument(
        "--budget-ms",
        type=float,
        default=50.0,
        help="Maximum allowed combined p95 latency in ms.",
    )
    args = parser.parse_args(argv)

    report = run_benchmark(
        args.model,
        args.map_dir,
        provider=args.provider,
        iters=args.iters,
        warmup_runs=args.warmup_runs,
        object_counts=tuple(args.object_counts),
        budget_ms=args.budget_ms,
    )
    print(_format_report(report))
    return 0 if report.passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
