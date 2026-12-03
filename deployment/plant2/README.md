# PlanT 2.0 ONNX Deployment

Standalone ONNX inference and CPU benchmarking for PlanT 2.0 on NVIDIA Jetson Orin Nano.

This contribution packages the ONNX deployment workflow. It does not include ROS 2 integration, live sensor input, or CARLA integration.

## Repository contents

| File | Purpose |
|---|---|
| `test_jetson.py` | Run ONNX inference on sample scenarios |
| `benchmark_threads.py` | Benchmark CPU inference with different thread counts |
| `benchmark_onnx.py` | Benchmark ONNX inference |
| `test_onnx.py` | Compare PyTorch and ONNX outputs |
| `export_onnx.py` | Export the PlanT model to ONNX |
| `requirements.txt` | Runtime Python dependencies |

The ONNX model (`plant_model.onnx`) and sample inference records are maintained separately and are not committed to this repository.

## Requirements

- Python 3.12
- ONNX Runtime
- NumPy
- Pillow

Install runtime dependencies:

```bash
uv venv --python 3.12
source .venv/bin/activate
uv pip install -r requirements.txt
```

## Model and sample data

Download `plant_model.onnx` from the WEAP26 Hugging Face model repository and place it in this directory.

Download the sample-record archive from the existing PlanT sample-data source and extract it to a directory on your machine.

The scripts support custom paths through environment variables:

```bash
export PLANT2_ONNX_PATH="/path/to/plant_model.onnx"
export PLANT2_SAMPLE_DIR="/path/to/sample_records"
```

If these variables are not set, the model defaults to `plant_model.onnx` beside the scripts, and sample records default to `~/plant2-deployment/sample_records`.

## Run inference

```bash
python test_jetson.py
```

## CPU benchmarking

```bash
python benchmark_threads.py
```

The benchmark tests 1, 2, 4, and 6 CPU threads.

## Model interface

Inputs:

| Input | Shape | Type |
|---|---|---|
| `idxs` | `[1, num_objects]` | int32 |
| `x_objs` | `[num_objects_plus_padding, 7]` | float32 |
| `route` | `[1, 20, 2]` | float32 |
| `speed_limit` | `[1]` | int32 |
| `bev` | `[1, 3, 128, 128]` | float32 |

Outputs:

| Output | Shape |
|---|---|
| Predicted path | `[1, 20, 2]` |
| Predicted waypoints | `[1, 8, 2]` |

The object dimension is dynamic. Batch size is 1.

## Jetson validation

Tested on an NVIDIA Jetson Orin Nano Developer Kit:

- Ubuntu 24.04.4 LTS
- Python 3.12.3
- ONNX Runtime 1.32.0
- CPU execution provider

Seven sample scenarios passed inference validation. Outputs had the expected shapes and contained finite values.

Measured results:

| Metric | Result |
|---|---:|
| Average latency | 48.29 ms |
| Median latency | 47.59 ms |
| Throughput | 20.71 inferences/s |

### CPU thread benchmark

| Threads | Average latency | Median latency | P95 latency | Throughput |
|---:|---:|---:|---:|---:|
| 1 | 156.13 ms | 153.61 ms | 171.18 ms | 6.40/s |
| 2 | 81.73 ms | 80.41 ms | 89.73 ms | 12.24/s |
| 4 | 47.67 ms | 46.95 ms | 51.95 ms | 20.98/s |
| 6 | 37.40 ms | 36.73 ms | 40.44 ms | 26.74/s |

Six threads performed best among the tested configurations.

## Export and numerical comparison

`export_onnx.py` and `test_onnx.py` are development utilities. They require the original PlanT source repository, its trained checkpoint, and the corresponding PyTorch/export dependencies. These are not included in the runtime requirements.

## Limitations

- CPU inference only; CUDA and TensorRT execution have not been validated.
- No ROS 2 node or live sensor integration.
- Validation covers sample-based inference and numerical execution, not real-world driving accuracy or safety.
