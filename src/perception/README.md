# AP1 Perception
---
Contains the perception team's codebase, revolving around the package 'ap1_perception', our ROS2 package.

## Road segmentation (`road_seg_node`)

Labels every pixel of the colour camera image with a class (road, and the other classes the
model knows) using YOLO26n-sem through onnxruntime, on CPU or GPU.

### Running

```bash
ros2 launch ap1_perception road_seg.launch.py
```

Launch arguments:

- `device:=cuda|cpu|auto`: `cuda` fails at startup if the GPU isn't usable, and `auto` uses
  the GPU when available. Defaults to `cuda` when `AP1_GPU=1`, `cpu` when `AP1_GPU=0`, and
  `auto` otherwise.
- `model_path:=/path/to/model.onnx`: defaults to `models/yolo26n-sem.onnx`, installed with
  the package.

Other settings (camera topics, rate cap, CPU threads) are in
[config/road_seg.yaml](config/road_seg.yaml). They're read at startup: edit and relaunch, no
rebuild needed. The full system launch (`ap1_bringup full_system.launch.py`) starts the
node with the same settings.

### Topics

| Topic | Type | Contents |
|---|---|---|
| `camera/camera/color/image_raw` (in) | `sensor_msgs/Image` | Camera image to segment |
| `camera/camera/color/camera_info` (in) | `sensor_msgs/CameraInfo` | Its intrinsics |
| `ap1/perception/road_seg/class_map` | `sensor_msgs/Image`, `mono8` | One class ID per pixel, at the model's resolution (768x432 for a 1920x1080 camera). The header is the camera image's (capture stamp, camera optical frame). |
| `ap1/perception/road_seg/camera_info` | `sensor_msgs/CameraInfo` | The camera's intrinsics scaled to the class map, so lidar points can be projected straight onto it |
| `ap1/perception/road_seg/label_info` | `vision_msgs/LabelInfo`, latched | Class ID → class name |

### Reading the class map

**Look classes up by name through `label_info`. Never hardcode IDs** such as `0 = road`.
Fine-tuning or swapping the model changes the IDs. `label_info` is latched, so a node that
starts late still receives it.

### Known limits

- **No lane output yet.** The class map isn't converted into lane boundaries. That's future
  work, and it will publish on `ap1/perception/lanes`.
- **Rate cap.** At most `rate_hz` (10 by default) frames per second of camera time. The
  20 Hz AP1 camera gets every other frame segmented.
- **Stats are at DEBUG level.** Every 10 s the node logs frame counts and per-step timings.
  See them with `--ros-args --log-level debug`.

## Running in Docker

Perception builds and runs in containers on CPU or GPU. See [docker/README.md](../../docker/README.md).
