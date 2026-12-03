import json
import os
import time
from pathlib import Path

import numpy as np
import onnxruntime as ort
from PIL import Image

MODEL = Path(os.environ.get(
    "PLANT2_ONNX_PATH",
    Path(__file__).resolve().parent / "plant_model.onnx"
))
SAMPLE_DIR = Path(os.environ.get(
    "PLANT2_SAMPLE_DIR",
    Path.home() / "plant2-deployment" / "sample_records"
))

def prepare_input(record_path):
    with open(record_path) as f:
        record = json.load(f)

    data = record["model_input"]

    # Load BEV image and convert it to channels-first float32.
    image_path = record_path.parent / data["BEV"]["png"]
    image = np.asarray(
        Image.open(image_path).convert("RGB"),
        dtype=np.float32
    ).transpose(2, 0, 1) / 255.0

    # Reproduce PlanT's generate_batch() logic for one sample.
    objects = np.asarray(data["x_objs"]["rows"], dtype=np.float32)
    object_count = len(objects)

    x_objs = np.zeros((object_count + 1, 7), dtype=np.float32)
    x_objs[1:] = objects

    idxs = np.arange(1, object_count + 1, dtype=np.int32).reshape(1, -1)

    route = np.asarray(
        data["route_original"]["points_xy_m"],
        dtype=np.float32
    )[None, :, :]

    speed_limit = np.asarray(
        [data["speed_limit"]["value"]],
        dtype=np.int32
    )

    bev = image[None, :, :, :]

    return {
        "idxs": idxs,
        "x_objs": x_objs,
        "route": route,
        "speed_limit": speed_limit,
        "bev": bev,
    }, object_count


def main():
    print("Loading ONNX model:", MODEL)
    print("Model exists:", MODEL.exists())

    if not MODEL.exists():
        raise FileNotFoundError(MODEL)

    options = ort.SessionOptions()
    options.intra_op_num_threads = 4
    options.inter_op_num_threads = 1

    session = ort.InferenceSession(
        str(MODEL),
        sess_options=options,
        providers=["CPUExecutionProvider"]
    )

    print("Execution providers:", session.get_providers())

    records = sorted(
        p for p in SAMPLE_DIR.glob("*.json")
        if p.name != "batch_example.json"
    )

    if not records:
        raise FileNotFoundError(f"No scenario JSON files found in {SAMPLE_DIR}")

    print("Scenarios found:", len(records))

    all_passed = True
    all_latencies = []

    for record_path in records:
        print(f"\n--- {record_path.name} ---")

        inputs, object_count = prepare_input(record_path)

        print("Object count:", object_count)
        print("Input shapes:")
        for name, value in inputs.items():
            print(f"  {name}: {value.shape}, {value.dtype}")

        # Warm up before measuring.
        for _ in range(3):
            pred_path, pred_wps = session.run(
                ["pred_path", "pred_wps"], inputs
            )

        # Measure 20 inference runs.
        latencies = []

        for _ in range(20):
            start = time.perf_counter()
            pred_path, pred_wps = session.run(
                ["pred_path", "pred_wps"], inputs
            )
            latencies.append((time.perf_counter() - start) * 1000)

        finite = (
            np.isfinite(pred_path).all()
            and np.isfinite(pred_wps).all()
        )

        avg_ms = float(np.mean(latencies))
        median_ms = float(np.median(latencies))

        print("Path output shape:", pred_path.shape)
        print("Waypoint output shape:", pred_wps.shape)
        print("Path sample:", pred_path[0, :3])
        print("Waypoint sample:", pred_wps[0, :3])
        print("Finite outputs:", finite)
        print(f"Average latency: {avg_ms:.2f} ms")
        print(f"Median latency: {median_ms:.2f} ms")

        passed = (
            finite
            and pred_path.shape == (1, 20, 2)
            and pred_wps.shape == (1, 8, 2)
        )

        print("Result:", "PASS" if passed else "FAIL")
        all_passed = all_passed and passed
        all_latencies.extend(latencies)

    print("\n==============================")
    print("OVERALL:", "ALL TESTS PASSED" if all_passed else "SOME TESTS FAILED")
    if all_latencies:
        print(f"Combined average latency: {np.mean(all_latencies):.2f} ms")
        print(f"Combined median latency: {np.median(all_latencies):.2f} ms")
        print(f"Combined throughput: {1000 / np.mean(all_latencies):.2f} inferences/sec")
    print("==============================")


if __name__ == "__main__":
    main()
