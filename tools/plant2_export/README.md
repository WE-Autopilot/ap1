# PlanT 2.0 Offline ONNX Export & Verification Runbook

This directory isolates offline PlanT 2.0 ONNX export tooling from the ROS 2
runtime packages (`src/planning/`). PyTorch, `onnx`, and upstream
`autonomousvision/plant2` are **not** required inside the AP1 runtime images.

## 1. Export PlanT 2.0 Checkpoint to ONNX (Opset 17)

1. Clone upstream `autonomousvision/plant2` at the pinned commit:
   ```bash
   git clone https://github.com/autonomousvision/plant2.git /tmp/plant2
   git -C /tmp/plant2 checkout 6269e5a43c6f6b984d2bd97e3ec4a025ebefbeef
   ```
2. Download `epoch=029_final_1.ckpt` from `SimonGer/PlanT2` (rev `e81b261f`).
3. Run the exporter (write weights outside the git repository, e.g. `/opt/ap1/models/plant2.onnx`):
   ```bash
   python3 tools/plant2_export/export_plant2_onnx.py \
     --plant2-repo /tmp/plant2 \
     --checkpoint /path/to/epoch=029_final_1.ckpt \
     --output /opt/ap1/models/plant2.onnx
   ```
   The script verifies the repo commit, checkpoint SHA-256, `onnx.checker`,
   exact I/O signature against `src/planning/test/fixtures/plant2_probe.json`,
   PyTorch vs. ORT CPU parity across `N = 0, 2, 6` objects (`atol=1e-4`), and
   prints the resulting `.onnx` SHA-256 digest (which you can pin in
   `src/planning/config/planner.yaml` via `model_sha256`).

## 2. Verify Real-Weight Numerical Parity (`< 1e-4`)

```bash
AP1_PLANT2_ONNX=/opt/ap1/models/plant2.onnx \
  pytest src/planning/test/test_plant2_probe.py
```

## 3. Benchmark Target GPU Latency (`< 50 ms` Combined p95)

```bash
python3 -m ap1_planning.plant2.benchmark \
  --model /opt/ap1/models/plant2.onnx \
  --map-dir src/planning/test/fixtures/test_map_bundle \
  --provider cuda \
  --iters 200 \
  --budget-ms 50.0
```

## 4. Regenerating the CI Dummy Fixture

```bash
python3 tools/plant2_export/generate_dummy_onnx.py
```
