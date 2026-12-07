import json
import sys
from pathlib import Path
from collections import Counter

import numpy as np
import torch
import onnxruntime as ort
from PIL import Image

PROJECT_ROOT = Path(__file__).resolve().parent.parent
SAMPLE_DIR = Path(
    "/home/dani/plant2_sample_records/plant2_sample_records"
)

sys.path.insert(0, str(PROJECT_ROOT / "PlanT"))

from dataset import generate_batch
from lit_module import LitHFLM

CHECKPOINT = PROJECT_ROOT / "checkpoints" / "epoch%3D029_final_1.ckpt"
ONNX_FILE = PROJECT_ROOT / "deployment" / "plant_model.onnx"


def prepare_input(record_path):
    with open(record_path) as f:
        record = json.load(f)

    data = record["model_input"]

    image_path = record_path.parent / data["BEV"]["png"]
    image = np.asarray(
        Image.open(image_path).convert("RGB"),
        dtype=np.float32
    ).transpose(2, 0, 1) / 255.0

    sample = {
        "input": data["x_objs"]["rows"],
        "output": [],
        "route_original": np.asarray(
            data["route_original"]["points_xy_m"],
            dtype=np.float32
        ),
        "speed_limit": int(data["speed_limit"]["value"]),
        "BEV": torch.from_numpy(image),
    }

    batch = generate_batch([sample])
    batch["y_objs"] = None
    return batch


def main():
    print("Loading PyTorch model...")
    lightning_model = LitHFLM.load_from_checkpoint(
        str(CHECKPOINT),
        map_location="cpu"
    )
    lightning_model.eval()

    print("Loading ONNX model...")
    session = ort.InferenceSession(
        str(ONNX_FILE),
        providers=["CPUExecutionProvider"]
    )

    records = sorted(
        p for p in SAMPLE_DIR.glob("*.json")
        if p.name != "batch_example.json"
    )

    all_passed = True

    for record_path in records:
        print(f"\n--- {record_path.name} ---")

        batch = prepare_input(record_path)
        object_count = batch["idxs"].shape[1]

        print("Object count:", object_count)

        with torch.inference_mode():
            _, _, (torch_path, torch_wps, _), _ = lightning_model(batch)

        onnx_inputs = {
            "idxs": batch["idxs"].numpy(),
            "x_objs": batch["x_objs"].numpy(),
            "route": batch["route_original"].numpy(),
            "speed_limit": batch["speed_limit"].numpy(),
            "bev": batch["BEV"].numpy(),
        }

        try:
            onnx_path, onnx_wps = session.run(
                ["pred_path", "pred_wps"],
                onnx_inputs
            )
        except Exception as e:
            print("ONNX FAILED:", e)
            all_passed = False
            continue

        path_diff = np.abs(torch_path.numpy() - onnx_path)
        wps_diff = np.abs(torch_wps.numpy() - onnx_wps)

        path_max = float(np.max(path_diff))
        wps_max = float(np.max(wps_diff))

        passed = (
            np.isfinite(onnx_path).all()
            and np.isfinite(onnx_wps).all()
            and path_max < 1e-4
            and wps_max < 1e-4
        )

        print("Path max difference:", path_max)
        print("Waypoint max difference:", wps_max)
        print("Finite outputs:", (
            np.isfinite(onnx_path).all()
            and np.isfinite(onnx_wps).all()
        ))
        print("Result:", "PASS" if passed else "FAIL")

        all_passed = all_passed and passed

    print("\n==============================")
    print("OVERALL:", "ALL TESTS PASSED" if all_passed else "SOME TESTS FAILED")
    print("==============================")


if __name__ == "__main__":
    main()
