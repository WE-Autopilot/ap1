
import time
from pathlib import Path

import numpy as np
import onnxruntime as ort

from test_onnx import prepare_input

PROJECT_ROOT = Path(__file__).resolve().parent.parent
ONNX_FILE = PROJECT_ROOT / "deployment" / "plant_model.onnx"

SAMPLE_DIR = Path(
    "/home/dani/plant2_sample_records/plant2_sample_records"
)
SAMPLE_FILE = SAMPLE_DIR / "01_urban_follow_lead.json"

WARMUP_RUNS = 5
BENCHMARK_RUNS = 30


def main():
    print("Loading ONNX model...")

    session = ort.InferenceSession(
        str(ONNX_FILE),
        providers=["CPUExecutionProvider"]
    )

    print("Preparing sample input...")

    batch = prepare_input(SAMPLE_FILE)

    inputs = {
        "idxs": batch["idxs"].numpy(),
        "x_objs": batch["x_objs"].numpy(),
        "route": batch["route_original"].numpy(),
        "speed_limit": batch["speed_limit"].numpy(),
        "bev": batch["BEV"].numpy(),
    }

    print("Warming up ONNX Runtime...")

    for _ in range(WARMUP_RUNS):
        session.run(["pred_path", "pred_wps"], inputs)

    print(f"Running benchmark ({BENCHMARK_RUNS} runs)...")

    timings = []

    for _ in range(BENCHMARK_RUNS):
        start = time.perf_counter()

        session.run(["pred_path", "pred_wps"], inputs)

        end = time.perf_counter()
        timings.append((end - start) * 1000)

    timings = np.array(timings)

    average = np.mean(timings)
    median = np.median(timings)
    minimum = np.min(timings)
    maximum = np.max(timings)
    throughput = 1000 / average

    print("\n========== ONNX CPU BENCHMARK ==========")
    print(f"Warm-up runs:       {WARMUP_RUNS}")
    print(f"Measured runs:      {BENCHMARK_RUNS}")
    print(f"Average latency:    {average:.2f} ms")
    print(f"Median latency:     {median:.2f} ms")
    print(f"Minimum latency:    {minimum:.2f} ms")
    print(f"Maximum latency:    {maximum:.2f} ms")
    print(f"Throughput:         {throughput:.2f} inferences/sec")
    print("========================================")


if __name__ == "__main__":
    main()
