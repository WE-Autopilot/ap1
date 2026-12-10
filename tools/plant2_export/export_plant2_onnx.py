#!/usr/bin/env python3
"""Reproducible PyTorch (.ckpt) -> ONNX (opset 17) exporter for PlanT 2.0.

Targets upstream ``autonomousvision/plant2`` commit
``6269e5a43c6f6b984d2bd97e3ec4a025ebefbeef`` and checkpoint
``SimonGer/PlanT2`` (``epoch=029_final_1.ckpt``, ``input_bev=true``,
``input_ego_speed=false``).

This script is intentionally isolated in ``tools/plant2_export/`` so PyTorch,
``onnx``, and upstream PlanT 2.0 remain outside the ROS 2 runtime Docker images.
"""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
from typing import Any, Dict, Sequence, Tuple

import numpy as np

_DEFAULT_PROBE_FIXTURE = (
    Path(__file__).resolve().parents[2]
    / "src"
    / "planning"
    / "test"
    / "fixtures"
    / "plant2_probe.json"
)
_INPUT_NAMES = ["x_objs", "idxs", "route_original", "speed_limit", "BEV"]
_OUTPUT_NAMES = ["path_points", "waypoints"]
_DYNAMIC_AXES = {
    "x_objs": {0: "object_table_rows"},
    "idxs": {1: "object_slots"},
}
_SHA256_CHUNK_BYTES = 1024 * 1024


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as fh:
        while True:
            chunk = fh.read(_SHA256_CHUNK_BYTES)
            if not chunk:
                break
            digest.update(chunk)
    return digest.hexdigest().lower()


def _verify_git_commit(repo_dir: Path, expected_commit: str) -> None:
    result = subprocess.run(
        ["git", "-C", str(repo_dir), "rev-parse", "HEAD"],
        capture_output=True,
        text=True,
        check=True,
    )
    actual = result.stdout.strip().lower()
    if actual != expected_commit.lower():
        raise RuntimeError(
            f"Upstream repo HEAD mismatch at '{repo_dir}': "
            f"expected {expected_commit}, got {actual}. "
            "Pass --allow-unverified-repo to override."
        )


def _extract_planning_outputs(raw_output: Any) -> Tuple[Any, Any]:
    """Extract ``(path_points[1, 20, 2], waypoints[1, 8, 2])`` from HFLM output."""
    candidates = []

    def _collect(item: Any) -> None:
        if hasattr(item, "shape"):
            candidates.append(item)
        elif isinstance(item, dict):
            for val in item.values():
                _collect(val)
        elif isinstance(item, (tuple, list)):
            for val in item:
                _collect(val)

    _collect(raw_output)
    path_points = next((t for t in candidates if tuple(t.shape) == (1, 20, 2)), None)
    waypoints = next((t for t in candidates if tuple(t.shape) == (1, 8, 2)), None)
    if path_points is None or waypoints is None:
        shapes = [tuple(t.shape) for t in candidates]
        raise RuntimeError(
            f"Could not locate path_points (1, 20, 2) and waypoints (1, 8, 2) "
            f"in HFLM forward output; found tensor shapes {shapes}."
        )
    return path_points, waypoints


def _load_plant2_model(plant2_repo: Path, checkpoint_path: Path):
    import torch

    repo_str = str(plant2_repo.resolve())
    if repo_str not in sys.path:
        sys.path.insert(0, repo_str)

    from PlanT.model import HFLM  # type: ignore[import-not-found]

    ckpt = torch.load(str(checkpoint_path), map_location="cpu", weights_only=False)
    cfg = ckpt["hyper_parameters"]["cfg"]
    model = HFLM(cfg.model.network, cfg)

    raw_state = ckpt["state_dict"]
    if all(k.startswith("model.") for k in raw_state):
        state_dict = {k[len("model."):]: v for k, v in raw_state.items()}
    else:
        state_dict = raw_state

    model.load_state_dict(state_dict, strict=True)
    model.eval()
    return model


def _make_sample_tensors(n_objs: int) -> Tuple[np.ndarray, ...]:
    """Build valid PlanT 2.0 numpy inputs for ``n_objs`` dynamic objects."""
    x_objs = np.zeros((n_objs + 1, 7), dtype=np.float32)
    if n_objs > 0:
        x_objs[1:, 0] = np.asarray([(i % 6) + 1 for i in range(n_objs)], dtype=np.float32)
        x_objs[1:, 1] = np.linspace(6.0, 6.0 + 4.0 * n_objs, n_objs, dtype=np.float32)
        x_objs[1:, 2] = np.asarray([(-1.0) ** i * 2.0 for i in range(n_objs)], dtype=np.float32)
        x_objs[1:, 5] = 2.0
        x_objs[1:, 6] = 4.5
    idxs = np.arange(1, n_objs + 1, dtype=np.int32).reshape(1, n_objs)

    route_original = np.zeros((1, 20, 2), dtype=np.float32)
    route_original[0, :, 0] = np.arange(20, dtype=np.float32)
    route_original[0, :, 1] = 0.0025 * (np.arange(20, dtype=np.float32) ** 2)

    speed_limit = np.asarray([0], dtype=np.int32)
    bev = np.empty((1, 3, 128, 128), dtype=np.float32)
    bev[:] = np.asarray([0.485, 0.456, 0.406], dtype=np.float32)[None, :, None, None]
    return x_objs, idxs, route_original, speed_limit, bev


def _build_empty_scene_inputs(fixture: Dict[str, Any]) -> Dict[str, np.ndarray]:
    scene = fixture["empty_scene"]
    layout = fixture["bev"]
    signature = fixture["onnx_probe"]

    bev_shape = signature["inputs"]["BEV"]["shape"]
    palette = np.asarray(layout["palette"], dtype=np.float32)
    bev = np.empty(bev_shape, dtype=np.float32)
    bev[:] = palette[layout["label_order"].index("background")][None, :, None, None]
    for landmark, label in scene["bev_landmark_label_ids"].items():
        row, col = layout["landmark_pixels_row_column"][landmark]
        bev[0, :, row, col] = palette[label]

    n_feat = signature["inputs"]["x_objs"]["shape"][1]
    return {
        "x_objs": np.zeros((1, n_feat), dtype=np.float32),
        "idxs": np.empty((1, 0), dtype=np.int32),
        "route_original": np.asarray([scene["route_original"]], dtype=np.float32),
        "speed_limit": np.asarray([scene["speed_limit"]], dtype=np.int32),
        "BEV": bev,
    }


def _verify_exported_onnx(
    output_path: Path,
    raw_model,
    fixture: Dict[str, Any],
    *,
    skip_parity_check: bool,
) -> None:
    import onnx
    import onnxruntime as ort
    import torch

    # 1. Structural check via onnx.checker
    model_proto = onnx.load(str(output_path))
    onnx.checker.check_model(model_proto)

    # 2. Exact signature comparison against plant2_probe.json["onnx_probe"]
    session = ort.InferenceSession(str(output_path), providers=["CPUExecutionProvider"])
    actual_inputs = {n.name: {"type": n.type, "shape": n.shape} for n in session.get_inputs()}
    actual_outputs = {n.name: {"type": n.type, "shape": n.shape} for n in session.get_outputs()}
    expected_sig = fixture["onnx_probe"]
    if actual_inputs != expected_sig["inputs"]:
        raise AssertionError(
            f"Exported ONNX input signature mismatch:\n"
            f"  expected: {expected_sig['inputs']}\n"
            f"  actual:   {actual_inputs}"
        )
    if actual_outputs != expected_sig["outputs"]:
        raise AssertionError(
            f"Exported ONNX output signature mismatch:\n"
            f"  expected: {expected_sig['outputs']}\n"
            f"  actual:   {actual_outputs}"
        )

    if skip_parity_check:
        return

    # 3. Upstream HFLM (PyTorch) vs ORT CPU parity across N = 0, 2, 6 objects
    with torch.no_grad():
        for n_objs in (0, 2, 6):
            np_inputs = _make_sample_tensors(n_objs)
            x_objs_t, idxs_t, route_t, sl_t, bev_t = (torch.from_numpy(a) for a in np_inputs)
            _, _, (pt_path, pt_wps, _), _ = raw_model(
                {
                    "x_objs": x_objs_t,
                    "idxs": idxs_t,
                    "route_original": route_t,
                    "speed_limit": sl_t,
                    "BEV": bev_t,
                    "y_objs": None,
                }
            )
            ort_path, ort_wps = session.run(
                _OUTPUT_NAMES,
                dict(zip(_INPUT_NAMES, np_inputs)),
            )
            np.testing.assert_allclose(ort_path, pt_path.cpu().numpy(), rtol=0.0, atol=1e-4)
            np.testing.assert_allclose(ort_wps, pt_wps.cpu().numpy(), rtol=0.0, atol=1e-4)

    # 4. empty_scene parity against plant2_probe.json reference outputs
    empty_feed = _build_empty_scene_inputs(fixture)
    expected_ref = fixture["empty_scene"]["reference_outputs"]
    ort_out = session.run(list(expected_ref), empty_feed)
    for name, actual in zip(expected_ref, ort_out):
        np.testing.assert_allclose(actual, expected_ref[name], rtol=0.0, atol=1e-4)


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--plant2-repo",
        type=Path,
        required=True,
        help="Path to local checkout of autonomousvision/plant2.",
    )
    parser.add_argument(
        "--checkpoint",
        type=Path,
        required=True,
        help="Path to PlanT 2.0 Lightning checkpoint (.ckpt).",
    )
    parser.add_argument(
        "--output",
        type=Path,
        required=True,
        help="Output .onnx file path (e.g. /opt/ap1/models/plant2.onnx).",
    )
    parser.add_argument(
        "--probe-fixture",
        type=Path,
        default=_DEFAULT_PROBE_FIXTURE,
        help="Path to plant2_probe.json fixture.",
    )
    parser.add_argument(
        "--allow-unverified-repo",
        action="store_true",
        help="Skip upstream git commit verification.",
    )
    parser.add_argument(
        "--allow-unverified-checkpoint",
        action="store_true",
        help="Skip checkpoint SHA-256 verification.",
    )
    parser.add_argument(
        "--skip-parity-check",
        action="store_true",
        help="Skip PyTorch vs ORT numerical parity verification.",
    )
    args = parser.parse_args(argv)

    fixture = json.loads(args.probe_fixture.read_text(encoding="utf-8"))

    if not args.allow_unverified_repo:
        _verify_git_commit(args.plant2_repo, fixture["upstream_commit"])

    if not args.allow_unverified_checkpoint:
        expected_ckpt_sha = fixture["checkpoint"]["sha256"]
        actual_ckpt_sha = _sha256_file(args.checkpoint)
        if actual_ckpt_sha != expected_ckpt_sha.lower():
            raise RuntimeError(
                f"Checkpoint SHA-256 mismatch for '{args.checkpoint}': "
                f"expected {expected_ckpt_sha}, got {actual_ckpt_sha}. "
                "Pass --allow-unverified-checkpoint to override."
            )

    import torch

    model = _load_plant2_model(args.plant2_repo, args.checkpoint)

    class PlanT2OnnxWrapper(torch.nn.Module):
        """ONNX-safe planning-only wrapper around ``HFLM``.

        Replaces HFLM's boolean-mask scatter loop (which traces into ``NonZero``
        + static ``Reshape`` ops that break on ``N = 0`` objects) with an
        exact masked sum over ``tok_emb``, drops the training-only forecasting
        head and attention map outputs, and preserves static output shapes.
        """

        def __init__(self, inner: torch.nn.Module) -> None:
            super().__init__()
            self.inner = inner

        def forward(self, x_objs, idxs, route_original, speed_limit, BEV):  # noqa: N803
            m = self.inner
            features = x_objs[:, 1:]
            class_ids = x_objs[:, 0:1]

            embedding = m.tok_emb[0](features) * (class_ids == 0.0).to(features.dtype)
            for i in range(1, len(m.tok_emb)):
                embedding = embedding + m.tok_emb[i](features) * (
                    class_ids == float(i)
                ).to(features.dtype)

            embedding = embedding[idxs]

            route_tok = m.route_emb(route_original.flatten(1))[:, None]
            embedding = torch.cat((route_tok, embedding), dim=1)

            speed_tok = m.speed_emb(speed_limit)[:, None]
            embedding = torch.cat((speed_tok, embedding), dim=1)

            if m.input_bev:
                bev_tok = m.bev_encoder(BEV)[:, None]
                embedding = torch.cat((bev_tok, embedding), dim=1)

            wp_tokens = m.wp_token.expand(embedding.shape[0], *m.wp_token.shape)
            embedding = torch.cat((wp_tokens, embedding), dim=1)

            x = m.model(inputs_embeds=embedding, output_attentions=False).last_hidden_state
            pred_wps = m.wp_generator(x[:, : m.wp_len, :])
            pred_path = m.path_generator(x[:, m.wp_len : m.wp_len + m.path_len, :])
            return pred_path.reshape(1, 20, 2), pred_wps.reshape(1, 8, 2)

    wrapper = PlanT2OnnxWrapper(model).eval()

    # Strictly use N = 2 objects so TorchScript never constant-folds N == 0
    # or conflates object_slots == 1 with batch == 1.
    export_args = tuple(torch.from_numpy(a) for a in _make_sample_tensors(n_objs=2))

    args.output.parent.mkdir(parents=True, exist_ok=True)
    with torch.no_grad():
        torch.onnx.export(
            wrapper,
            export_args,
            str(args.output),
            opset_version=17,
            do_constant_folding=True,
            dynamo=False,
            input_names=_INPUT_NAMES,
            output_names=_OUTPUT_NAMES,
            dynamic_axes=_DYNAMIC_AXES,
        )

    _verify_exported_onnx(
        args.output,
        model,
        fixture,
        skip_parity_check=args.skip_parity_check,
    )

    out_sha256 = _sha256_file(args.output)
    print(f"Exported and verified PlanT 2.0 ONNX model: {args.output}")
    print(f"SHA-256: {out_sha256}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
