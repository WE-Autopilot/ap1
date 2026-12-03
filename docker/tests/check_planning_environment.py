import argparse
from importlib.metadata import distributions
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import ap1_planning
import lanelet2
import numpy as np
import onnxruntime as ort
from vision_msgs.msg import Detection3DArray


def run_add_model(provider, profile_path=None):
    options = ort.SessionOptions()
    options.graph_optimization_level = ort.GraphOptimizationLevel.ORT_DISABLE_ALL
    if profile_path is not None:
        options.enable_profiling = True
        options.profile_file_prefix = str(profile_path)

    model = Path(__file__).with_name("add.onnx")
    session = ort.InferenceSession(model, sess_options=options, providers=[provider])
    inputs = {"x": np.array([2.0], dtype=np.float32), "y": np.array([3.0], dtype=np.float32)}
    result, = session.run(None, inputs)
    np.testing.assert_array_equal(result, np.array([5.0], dtype=np.float32))

    if profile_path is not None:
        events = json.loads(Path(session.end_profiling()).read_text(encoding="utf-8"))
        assert any(
            event.get("args", {}).get("op_name") == "Add"
            and event["args"].get("provider") == provider
            for event in events
        )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("variant", choices=("cpu", "gpu"))
    parser.add_argument("--cuda", action="store_true")
    args = parser.parse_args()
    if args.cuda and args.variant != "gpu":
        parser.error("--cuda requires the GPU variant")

    runtime_wheels = {"onnxruntime", "onnxruntime-gpu"}
    installed_wheels = {item.metadata["Name"].lower() for item in distributions()} & runtime_wheels
    expected_wheel = "onnxruntime-gpu" if args.variant == "gpu" else "onnxruntime"
    assert installed_wheels == {expected_wheel}, installed_wheels
    cuda_provider = "CUDAExecutionProvider"
    assert (cuda_provider in ort.get_available_providers()) == (args.variant == "gpu")
    run_add_model("CPUExecutionProvider")
    if args.cuda:
        with TemporaryDirectory() as temp:
            run_add_model(cuda_provider, Path(temp) / "profile")


if __name__ == "__main__":
    main()
