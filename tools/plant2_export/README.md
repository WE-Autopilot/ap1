# PlanT 2.0 Offline ONNX Export, Hugging Face Release & Download Runbook

This directory isolates offline PlanT 2.0 ONNX export tooling from the ROS 2
runtime packages (`src/planning/`). PyTorch, `onnx`, and upstream
`autonomousvision/plant2` are **not** required inside the AP1 runtime images.

- **Hugging Face Repo:** `WEAP26/ap1-plant2-onnx`
- **Release Tag:** `v1.0.0`
- **Runtime Model Path:** `/opt/ap1/models/plant2.onnx`
- **Pinned SHA-256 (`v1.0.0`):** `ed4b7c3112004d9f11111ee2b45cd35817144646427bea22c7835d51b0826376`

---

## 1. Download Pre-Exported Weights (`v1.0.0`)

Use this on `weap-jetson` or any development/CI host that only needs the
exported ONNX model.

```bash
pip install -U huggingface_hub
# If the WEAP26/ap1-plant2-onnx repo is private:
hf auth login

sudo mkdir -p /opt/ap1/models && sudo chown "$USER:$USER" /opt/ap1/models
hf download WEAP26/ap1-plant2-onnx plant2.onnx \
  --revision v1.0.0 \
  --local-dir /opt/ap1/models
```

Verify the downloaded file's SHA-256 against the pinned digest in
`src/planning/config/planner.yaml` (`model_sha256`):

```bash
sha256sum /opt/ap1/models/plant2.onnx
```

---

## 2. Export `plant2.onnx` From Scratch & Upload `v1.0.0` to Hugging Face

Run these steps once in a Python environment with PyTorch, `onnx`,
`onnxruntime`, and `huggingface_hub`.

### 2.1 Set Up Export Environment & Upstream Code

```bash
python3 -m venv /tmp/plant2-export-venv
source /tmp/plant2-export-venv/bin/activate
pip install -U pip torch==2.6.0 onnx onnxruntime huggingface_hub \
  timm hydra-core omegaconf transformers pytorch-lightning

git clone https://github.com/autonomousvision/plant2.git /tmp/plant2
git -C /tmp/plant2 checkout 6269e5a43c6f6b984d2bd97e3ec4a025ebefbeef
```

### 2.2 Download Upstream Checkpoint (`SimonGer/PlanT2`)

```bash
mkdir -p /tmp/plant2-ckpt
hf download SimonGer/PlanT2 epoch=029_final_1.ckpt \
  --revision e81b261f8b92b20225d020fe9b7a0470c1434d96 \
  --local-dir /tmp/plant2-ckpt
```

### 2.3 Export & Verify ONNX (Opset 17)

Write the output outside the git repository (e.g., `/opt/ap1/models/plant2.onnx`):

```bash
sudo mkdir -p /opt/ap1/models && sudo chown "$USER:$USER" /opt/ap1/models
python3 tools/plant2_export/export_plant2_onnx.py \
  --plant2-repo /tmp/plant2 \
  --checkpoint /tmp/plant2-ckpt/epoch=029_final_1.ckpt \
  --output /opt/ap1/models/plant2.onnx
```

The script verifies:
1. Upstream git commit (`6269e5a43c6f6b984d2bd97e3ec4a025ebefbeef`)
2. Checkpoint SHA-256 (`2f896d8d7640d4b7b68bcef8615a73e9761e850870a24f914c4c908f0f2199f4`)
3. `onnx.checker.check_model`
4. Exact I/O signature against `src/planning/test/fixtures/plant2_probe.json`
5. PyTorch vs. ORT CPU numerical parity across `N = 0, 2, 6` objects and `empty_scene` (`atol=1e-4`)
6. Prints the exported `plant2.onnx` SHA-256 digest (pin this in `src/planning/config/planner.yaml` under `model_sha256`).

### 2.4 Upload & Tag `v1.0.0` on `WEAP26`

```bash
hf auth login

# Create the model repo under WEAP26 (add --private if you want it private)
hf repo create WEAP26/ap1-plant2-onnx --repo-type model --exist-ok

# Upload plant2.onnx
hf upload WEAP26/ap1-plant2-onnx /opt/ap1/models/plant2.onnx plant2.onnx \
  --commit-message "Release PlanT 2.0 ONNX opset 17 (v1.0.0)"

# Tag the release as v1.0.0
hf repo tag create WEAP26/ap1-plant2-onnx v1.0.0 --repo-type model \
  -m "PlanT 2.0 ONNX opset 17 export from SimonGer/PlanT2 epoch=029_final_1.ckpt"
```

---

## 3. Verify Real-Weight Parity (`< 1e-4`) & Target GPU Latency (`< 50 ms`)

```bash
# Numerical parity (raw ORT + OnnxPlanT2Proposer CARLA->ROS flip)
AP1_PLANT2_ONNX=/opt/ap1/models/plant2.onnx \
  pytest src/planning/test/test_plant2_probe.py -v

# Target GPU latency gate (< 50 ms combined p95 across N = 0, 5, 20)
python3 -m ap1_planning.plant2.benchmark \
  --model /opt/ap1/models/plant2.onnx \
  --map-dir src/planning/test/fixtures/test_map_bundle \
  --provider cuda \
  --iters 200 \
  --warmup-runs 5 \
  --object-counts 0 5 20 \
  --budget-ms 50.0
```

---

## 4. Regenerating the CI Dummy Fixture

```bash
python3 tools/plant2_export/generate_dummy_onnx.py
```
