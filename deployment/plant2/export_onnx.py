
import sys
from pathlib import Path

import torch
import onnx

# Locate the PlanT source files
PROJECT_ROOT = Path(__file__).resolve().parent.parent
PLANT_DIR = PROJECT_ROOT / "PlanT"
CHECKPOINT = PROJECT_ROOT / "checkpoints" / "epoch%3D029_final_1.ckpt"
OUTPUT = PROJECT_ROOT / "deployment" / "plant_model.onnx"

sys.path.insert(0, str(PLANT_DIR))

from lit_module import LitHFLM


class PlanTExportWrapper(torch.nn.Module):
    """Expose only PlanT's path and waypoint predictions."""

    def __init__(self, plant_model):
        super().__init__()
        self.plant_model = plant_model

    def forward(self, idxs, x_objs, route, speed_limit, bev):
        batch = {
            "idxs": idxs,
            "x_objs": x_objs,
            "route_original": route,
            "speed_limit": speed_limit,
            "BEV": bev,
            "y_objs": None,
        }

        _, _, (pred_path, pred_wps, _), _ = self.plant_model(batch)

        return pred_path, pred_wps


def main():
    print("Loading PlanT checkpoint...")

    lightning_model = LitHFLM.load_from_checkpoint(
        str(CHECKPOINT),
        map_location="cpu",
    )
    lightning_model.eval()

    wrapper = PlanTExportWrapper(lightning_model.model)
    wrapper.eval()

    print("Creating example inputs...")

    # Three objects plus the padding row created by generate_batch.
    idxs = torch.tensor([[1, 2, 3]], dtype=torch.int32)
    x_objs = torch.zeros((4, 7), dtype=torch.float32)

    x_objs[1:] = torch.tensor(
        [
            [1.0, 18.0, 0.0, 0.0, 32.4, 2.1635, 4.7918],
            [1.0, 25.0, 3.0, 0.0, 0.0, 2.0, 4.5],
            [2.0, 12.0, -2.0, 0.0, 0.0, 0.5, 0.5],
        ],
        dtype=torch.float32,
    )

    route = torch.zeros((1, 20, 2), dtype=torch.float32)
    route[0, :, 0] = torch.arange(2.5, 22.5, 1.0)

    speed_limit = torch.tensor([0], dtype=torch.int32)
    bev = torch.zeros((1, 3, 128, 128), dtype=torch.float32)

    example_inputs = (idxs, x_objs, route, speed_limit, bev)

    print("Checking wrapper output...")
    with torch.inference_mode():
        path, waypoints = wrapper(*example_inputs)

    print("Path shape:", tuple(path.shape))
    print("Waypoints shape:", tuple(waypoints.shape))

    print("Exporting ONNX...")
    torch.onnx.export(
        wrapper,
        example_inputs,
        str(OUTPUT),
        input_names=[
            "idxs",
            "x_objs",
            "route",
            "speed_limit",
            "bev",
        ],
        output_names=["pred_path", "pred_wps"],
        dynamic_axes={
            "idxs": {1: "num_objects"},
            "x_objs": {0: "num_objects_plus_padding"},
            "pred_path": {0: "batch_size"},
            "pred_wps": {0: "batch_size"},
        },
        opset_version=18,
        dynamo=False,
    )

    print("Checking exported ONNX file...")
    onnx_model = onnx.load(str(OUTPUT))
    onnx.checker.check_model(onnx_model)

    print("ONNX export successful!")
    print("Saved to:", OUTPUT)


if __name__ == "__main__":
    main()
