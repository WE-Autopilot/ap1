# Planning

## Compilation

> Note: If you want clangd to provide good autocorrect do: `colcon build --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=1` and `cp build/compile_commands.json .`

Build with: `colcon build --packages-up-to ap1_planning`.

---

## PlanT 2.0 Inference Engine (`plant2_node`)

`plant2_node` converts the active `GlobalRoute`, localization pose/TF, detections, and Lanelet2 map into PlanT 2.0 tensors, runs inference (`onnx` or `mock`), and publishes `/ap1/planning/candidate_path` (`ap1_msgs/CandidatePath`) in ROS `base_link` stamped with the localization pose's `ref_stamp`.

### 1. Download Model Weights (`v1.0.0`)

```bash
pip install -U huggingface_hub
sudo mkdir -p /opt/ap1/models && sudo chown "$USER:$USER" /opt/ap1/models
hf download WEAP26/ap1-plant2-onnx plant2.onnx \
  --revision v1.0.0 \
  --local-dir /opt/ap1/models
```

See `tools/plant2_export/README.md` for offline export and SHA-256 verification details.

### 2. Running `plant2_node`

**On-vehicle GPU (strict CUDA enforcement — fails fast if CUDA is unavailable):**

```bash
ros2 run ap1_planning plant2_node --ros-args \
  --params-file src/planning/config/planner.yaml \
  -p map_bundle_dir:=/path/to/map_bundle \
  -p proposer_mode:=onnx \
  -p model_path:=/opt/ap1/models/plant2.onnx \
  -p execution_provider:=cuda
```

**CPU / local development without weights (`mock` route-following proposer):**

```bash
ros2 run ap1_planning plant2_node --ros-args \
  -p map_bundle_dir:=/path/to/map_bundle \
  -p proposer_mode:=mock \
  -p mock_speed_mps:=2.0
```

### 3. Key Parameters (`config/planner.yaml`)

| Parameter | Default (`planner.yaml`) | Description |
| :--- | :--- | :--- |
| `map_bundle_dir` | `""` (required) | Lanelet2 map bundle directory |
| `proposer_mode` | `"onnx"` | `"onnx"` (fails fast if model invalid) or `"mock"` |
| `model_path` | `"/opt/ap1/models/plant2.onnx"` | Path to exported opset-17 `.onnx` weights |
| `model_sha256` | `ed4b7c31...` (`v1.0.0`) | SHA-256 hex digest verified at startup in `"onnx"` mode (set `""` to disable) |
| `execution_provider` | `"auto"` | `"cuda"` (strict GPU), `"cpu"`, or `"auto"` (prefers CUDA, warns on fallback) |
| `warmup_runs` | `2` | Startup warmup passes (`N = 0` and `N = 1` objects) |
| `mock_speed_mps` | `2.0` | Constant speed (`[0.0, 3.0]` m/s) used in `"mock"` mode |
| `adapter_latency_budget_ms` | `15.0` | Preprocessing latency warning threshold |
| `inference_latency_budget_ms` | `35.0` | ONNX inference latency warning threshold |
| `total_latency_budget_ms` | `50.0` | Combined `adapter + inference` warning threshold |

### 4. ROS 2 Interfaces

- **Subscriptions:**
  - `/ap1/planning/route` (`ap1_msgs/GlobalRoute`, `RELIABLE` / `TRANSIENT_LOCAL`)
  - `/ap1/localization/pose` (`geometry_msgs/PoseWithCovarianceStamped`)
  - `/ap1/localization/objects` (`vision_msgs/Detection3DArray`)
  - `/tf` (`base_link <- map`)
- **Publications:**
  - `/ap1/planning/candidate_path` (`ap1_msgs/CandidatePath`, `RELIABLE` / `VOLATILE` / `KEEP_LAST(1)`, skipped fail-closed on input guard or inference fault)
  - `/ap1/planning/debug_bev` (`sensor_msgs/Image` `rgb8`, published on-demand when subscribed)

### 5. Direct Python API (Zero-ROS Core)

```python
from ap1_planning.map import Lanelet2MapView
from ap1_planning.plant2 import (
    PlanT2InputAdapter,
    ProposerConfig,
    create_path_proposer,
)

map_view = Lanelet2MapView.from_directory("/path/to/map_bundle")
adapter = PlanT2InputAdapter(map_view)
proposer = create_path_proposer(
    ProposerConfig(
        mode="onnx",
        model_path="/opt/ap1/models/plant2.onnx",
        execution_provider="cuda",
        warmup_runs=2,
    )
)

inputs = adapter.build_inputs(snapshot)          # SceneSnapshot -> PlanT2ModelInputs
proposal = proposer.propose(inputs)              # CandidatePathProposal (ROS base_link)
# proposal.spatial_path_base       -> float64[20, 2]
# proposal.temporal_waypoints_base -> float64[8, 2]
```

### 6. Testing & Benchmarking

```bash
# Full CI suite (no weights required; uses fixtures/plant2_dummy.onnx)
colcon test --packages-select ap1_planning

# Headless end-to-end PnC smoke test (after building ap1_bringup, ap1_planning, ap1_control)
./scripts/software_smoke_test.sh

# Real-weight numerical parity gate (< 1e-4)
AP1_PLANT2_ONNX=/opt/ap1/models/plant2.onnx \
  pytest src/planning/test/test_plant2_probe.py -v

# Latency benchmark (< 50 ms combined p95)
python3 -m ap1_planning.plant2.benchmark \
  --model /opt/ap1/models/plant2.onnx \
  --map-dir src/planning/test/fixtures/test_map_bundle \
  --provider cuda --iters 200 --budget-ms 50.0
```
