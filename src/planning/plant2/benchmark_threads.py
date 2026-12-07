import time
import os
from pathlib import Path

import numpy as np
import onnxruntime as ort

from test_jetson import prepare_input

MODEL = Path(os.environ.get(
    "PLANT2_ONNX_PATH",
    Path(__file__).resolve().parent / "plant_model.onnx"
))
SAMPLE_DIR = Path(os.environ.get(
    "PLANT2_SAMPLE_DIR",
    Path.home() / "plant2-deployment" / "sample_records"
))

THREAD_COUNTS = [1, 2, 4, 6]
WARMUP_RUNS = 5
MEASURED_RUNS = 20


def benchmark(thread_count, records):
    options = ort.SessionOptions()
    options.intra_op_num_threads = thread_count
    options.inter_op_num_threads = 1

    session = ort.InferenceSession(
        str(MODEL),
        sess_options=options,
        providers=["CPUExecutionProvider"]
    )

    latencies = []

    for record_path in records:
        inputs, _ = prepare_input(record_path)

        # Warm up this scenario.
        for _ in range(WARMUP_RUNS):
            session.run(["pred_path", "pred_wps"], inputs)

        # Measure inference only (not image loading or preprocessing).
        for _ in range(MEASURED_RUNS):
            start = time.perf_counter()
            session.run(["pred_path", "pred_wps"], inputs)
            latencies.append((time.perf_counter() - start) * 1000)

    return np.asarray(latencies)


def main():
    records = sorted(
        p for p in SAMPLE_DIR.glob("*.json")
        if p.name != "batch_example.json"
    )

    if not MODEL.exists():
        raise FileNotFoundError(MODEL)
    if not records:
        raise FileNotFoundError(f"No scenarios found in {SAMPLE_DIR}")

    print("Jetson CPU thread benchmark")
    print("Scenarios:", len(records))
    print("Warm-ups per scenario:", WARMUP_RUNS)
    print("Measured runs per scenario:", MEASURED_RUNS)
    print("Thread configurations:", THREAD_COUNTS)

    results = []

    for thread_count in THREAD_COUNTS:
        print(f"\nTesting {thread_count} CPU thread(s)...")

        latencies = benchmark(thread_count, records)

        average = float(np.mean(latencies))
        median = float(np.median(latencies))
        p95 = float(np.percentile(latencies, 95))
        throughput = 1000 / average

        results.append(
            (thread_count, average, median, p95, throughput)
        )

        print(f"Average:    {average:.2f} ms")
        print(f"Median:     {median:.2f} ms")
        print(f"95th pct:   {p95:.2f} ms")
        print(f"Throughput: {throughput:.2f} inferences/sec")

    print("\n========== SUMMARY ==========")
    print("Threads | Average | Median | P95    | Inferences/sec")
    for threads, avg, med, p95, throughput in results:
        print(
            f"{threads:7d} | {avg:7.2f} | {med:6.2f} | "
            f"{p95:6.2f} | {throughput:14.2f}"
        )

    best = min(results, key=lambda result: result[1])
    print(
        f"\nBest average latency: {best[1]:.2f} ms "
        f"with {best[0]} thread(s)"
    )


if __name__ == "__main__":
    main()
