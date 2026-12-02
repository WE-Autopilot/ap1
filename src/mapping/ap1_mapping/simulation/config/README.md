[simulation](../README.md) · [recorder](../recorder/README.md) · [filter](../FILTER.md) · [common](../common/README.md) · **config** · [tests](../../../test/README.md)

# Config

| File | What |
|---|---|
| [recording.yaml](recording.yaml) | recorder settings: map, tick, speed, bag folder ([recorder/](../recorder/README.md#recording-a-raw-bag)) |
| [airy_lite.yaml](airy_lite.yaml) | the kart's LiDAR, RoboSense Airy Lite |
| [cv7_ahrs.yaml](cv7_ahrs.yaml) | the kart's IMU, MicroStrain 3DM-CV7-AHRS |
| [mounts.yaml](mounts.yaml) | where each sensor sits on the kart |

**Contents:** [Mount positions](#mount-positions) · [Adding a sensor](#adding-a-sensor) ·
[Specs and sources](#specs-and-sources)

## Mount positions

[config/mounts.yaml](mounts.yaml) is the one place that says where each
sensor sits relative to `base_link`, in ROS axes (x forward, y left, z up,
metres; roll/pitch/yaw in degrees). The recorder uses it for two things that
must agree: where the sensors are attached in CARLA, and the bag's `/tf_static`.
The filter passes that `/tf_static` through.

Mounts can be tilted, rotated or upside down: set `rpy`, e.g. `[0.0, 10.0, 0.0]`
tilts forward 10° and `[180.0, 0.0, 0.0]` is upside down. Keep variants in
separate files. The filter works in each sensor's own frame and never assumes it
is upright, so only `mounts.yaml`, the recorder's rotation, the LIO-SAM
extrinsics and the ground-circle check (step 6 below) change.

### Extrinsics

| Transform | xyz (m) | rpy (°) | Source | Used by |
|---|---|---|---|---|
| LiDAR → `base_link` | `[0.0, 0.0, 2.5]` | `[0, 0, 0]` | [est] `mounts.yaml` (roof-mounted per ICD) | `/tf_static` |
| IMU → `base_link` | `[0.0, 0.0, 1.5]` | `[0, 0, 0]` | [est] `mounts.yaml` | `/tf_static` |
| LiDAR → IMU (LIO-SAM `T_lb`) | `[0.0, 0.0, -1.0]` | `[0, 0, 0]` | [est] from the rows above | LIO-SAM `extrinsicTrans` / `extrinsicRot` |

LIO-SAM `params.yaml`:

```yaml
extrinsicTrans: [0.0, 0.0, -1.0]
extrinsicRot: [1.0, 0.0, 0.0,
               0.0, 1.0, 0.0,
               0.0, 0.0, 1.0]
extrinsicRPY: [1.0, 0.0, 0.0,
               0.0, 1.0, 0.0,
               0.0, 0.0, 1.0]
```

`extrinsicTrans` is the IMU's position in the LiDAR frame (LIO-SAM's
`imuPreintegration.cpp` gets the IMU pose as `lidarPose.compose(lidar2Imu)`,
with `lidar2Imu` built from `+extrinsicTrans`), so the IMU 1 m below gives
`-1.0`. For other mounts, with `R`, `p` from `mounts.yaml` (`l` LiDAR, `i` IMU):

- `extrinsicRot = R_lᵀ · R_i`
- `extrinsicTrans = R_lᵀ · (p_i − p_l)`
- `extrinsicRPY = extrinsicRotᵀ` (LIO-SAM's ROS 2 branch; ROS 1 differs)

E.g. the LiDAR upside down gives `extrinsicRot = extrinsicRPY = diag(1, -1, -1)`
and `extrinsicTrans = [0.0, 0.0, 1.0]`.

### When the real mount positions are known

The current values are estimates (lidar 2.5 m up, IMU 1.5 m up, both level and
centred).

1. Put the real values in `mounts.yaml` and change the `[est]` tags to their source.
2. Check where `base_link` is defined on the kart. The CARLA car's origin is
   assumed to be `base_link`; if they differ, the mounts need that offset.
3. Update the extrinsics table above, including the LIO-SAM values.
4. Record a new raw bag and filter it. Existing bags keep the old positions.
5. Check in rviz that `lidar_link` / `imu_link` sit in the right places.
6. Check the circle of empty ground around the car in the point cloud. It
   exists because the lowest beam only reaches the ground some distance away,
   so its radius (height / tan(downward beam angle)) confirms the lidar height
   and orientation:
   - Upright, the lowest beam points 11.5° down: radius ≈ 4.9 × height, about
     12.3 m at 2.5 m.
   - Upside down, the top edge (33.5°) faces down: radius ≈ 1.5 × height,
     about 3.8 m at 2.5 m.

## Adding a sensor

Copy the closest existing config, change the values to the new datasheet, and
pass it with `--lidar` or `--imu`. No code changes are needed. Every sensor needs
its own `topics.input` and `topics.output`. Keep a source comment on each value,
as the existing configs do. Unknown keys, missing required keys and values of the
wrong type are errors.

### LiDAR config

| Key | Required | Meaning |
|---|---|---|
| `name` | no | label in the summary output |
| `version` | no | bump when a value changes; goes in bag names |
| `topics.input` / `topics.output` | yes | raw CARLA topic in, filtered topic out |
| `frame_id` | yes | frame id of the output clouds |
| `input_left_handed` | no (false) | flip y if the bag is in CARLA's left-handed frame |
| `rotation_hz` | yes | sweeps per second |
| `beams.count`, `beams.lower_deg`, `beams.upper_deg` | one of these two | evenly spaced beams |
| `beams.elevations_deg: [...]` | | explicit beam angles, for uneven spacing; list order = ring order |
| `beams.tolerance_deg` | yes | max distance from a CARLA ray to a real beam |
| `min_range_m` | no (0) | blind zone |
| `max_range_m` | yes | a number, or zones like `noise.range_accuracy` with `range_m`, covering every beam |
| `horizontal_fov_deg: [start, end]` | no (360°) | azimuth limits, counter-clockwise, 0° = forward |
| `azimuth_resolution_deg` | yes | horizontal angle between points on a ring |
| `noise.range_accuracy` | no (no noise) | list of zones: `channels: [first, last]` (1-based, optional = all beams) and `steps: [[up_to_m, stddev_m], ...]` |
| `noise.dropout_rate` | no (0) | fraction of returns removed at random |
| `intensity_scale` | no (1) | multiplier on CARLA intensity |
| `seed` | no (0) | random seed |

Not supported: non-repetitive scan patterns (e.g. Livox), dual returns, and
output layouts other than XYZIRT.

### IMU config

Values can be bare numbers (SI) or strings with a unit as the datasheet prints
them, e.g. `30 ug/rtHz`, `0.14 deg/rt-h`, `0.75 mg`. Units: `m/s^2`, `g`, `mg`,
`ug`, `rad/s`, `deg/s`, `deg/h`, `rad`, `deg`, `s`, `min`, `h`, each with an
optional `/rtHz`, plus the random walks `m/s/rt-h`, `deg/rt-h`, `rad/rt-h`. Each
key only takes its kind of unit (e.g. a time for `*_time`).

| Key | Required | Meaning |
|---|---|---|
| `name` | no | label in the summary output |
| `version` | no | bump when a value changes; goes in bag names |
| `topics.input` / `topics.output` | yes | raw CARLA topic in, filtered topic out |
| `frame_id` | yes | frame id of the output messages |
| `input_left_handed` | no (false) | convert from CARLA's left-handed frame |
| `rate_hz` | yes | output rate; faster input is decimated |
| `accel.noise_density` / `gyro.noise_density` | no (0) | white noise; per-sample σ = density × √rate. Also accepts the random-walk figure (`deg/rt-h`) |
| `accel.white_noise_stddev` / `gyro.white_noise_stddev` | no | per-sample σ at `rate_hz`, e.g. read off an Allan plot; replaces `noise_density` |
| `accel.turn_on_bias` / `gyro.turn_on_bias` | no (0) | bias drawn once per run, as 1σ |
| `accel.bias_instability` / `gyro.bias_instability` | no (0) | datasheet bias instability B; Gauss-Markov σ = B × 0.664 / 0.618 |
| `accel.bias_correlation_time` / `gyro.bias_correlation_time` | if bias_instability set | Gauss-Markov τ |
| `orientation` | no, but LIO-SAM needs it | leave out if the sensor doesn't output orientation; output is then marked unknown |
| `orientation.roll_pitch_stddev`, `.heading_stddev` | no (0) | orientation error σ |
| `orientation.correlation_time` | if the stddevs are set | how fast the error wanders |
| `seed` | no (0) | random seed |

## Specs and sources

### RoboSense Airy Lite

Source: [RoboSense Airy Lite product manual](https://robosense-robotics.github.io/product-manual/en/AiryLite/)
unless noted.

| Spec | Datasheet | Config value |
|---|---|---|
| Channels | 24 | `beams.count: 24` |
| Vertical FOV | −11.5° to +33.5° | `beams.lower_deg/upper_deg` |
| Vertical resolution | 1.96° | evenly spaced: 45° / 23 = 1.96° |
| Horizontal FOV | 360° | — |
| Horizontal resolution | 0.6° | `azimuth_resolution_deg: 0.6` |
| Frame rate | 10 Hz | `rotation_hz: 10` |
| Points per second | 144,000 (24 × 600 × 10) | result of the above |
| Max range | 60 m (30 m @10% outer zones, 40 m @10% central −0.25° to +22.25°) | `max_range_m`: 40 m channels 7–18, 30 m others |
| Blind zone | < 0.1 m | `min_range_m: 0.1` |
| Range accuracy, channels 7–18 | 0.5 cm (0–10 m), 1 cm (10–40 m) | `noise.range_accuracy` |
| Range accuracy, channels 1–6, 19–24 | 1 cm (0–30 m), 1.5 cm (30–40 m) | `noise.range_accuracy` |
| Return mode | strongest only | single return, as CARLA does |
| Reflectivity | 1–255 | `intensity_scale: 255` |

### MicroStrain 3DM-CV7-AHRS

Source: [Parker MicroStrain 3DM-CV7 datasheet, doc 8400-0141 Rev C (2023)](https://www.mouser.com/datasheet/2/1083/Parker_8400_0141_3DM_CV7_Datasheet-3239993.pdf)
unless noted.

| Spec | Datasheet | Config value | Used as |
|---|---|---|---|
| Output rate | 1–1000 Hz (configurable) | `rate_hz: 100` | MicroStrain ROS driver default for `/imu/data` |
| Accel noise density | 30 µg/√Hz | `accel.noise_density: 30 ug/rtHz` | documentation; overridden below |
| Accel white noise at 100 Hz | Allan deviation ~150 µg at 0.01 s | `accel.white_noise_stddev: 150 ug` | per-sample σ = 1.5e-3 m/s² |
| Accel turn-on bias | 40 µg | `accel.turn_on_bias: 13.3 ug` | constant bias per run, 40 µg as a 3σ bound |
| Accel bias instability | 18 µg | `accel.bias_instability: 18 ug` | Gauss-Markov σ = 19 µg |
| Accel bias correlation time | Allan minimum ~20 s | `accel.bias_correlation_time: 10 s` | Gauss-Markov τ = 20 s / 1.89 |
| Gyro noise density | 8.5 °/h/√Hz (ARW 0.14 °/√h) | `gyro.noise_density: 8.5 deg/h/rtHz` | documentation; overridden below |
| Gyro white noise at 100 Hz | Allan deviation ~75 °/h at 0.01 s | `gyro.white_noise_stddev: 75 deg/h` | per-sample σ = 3.6e-4 rad/s |
| Gyro turn-on bias | 0.004 °/s | `gyro.turn_on_bias: 0.00133 deg/s` | constant bias per run, 0.004 °/s as a 3σ bound |
| Gyro bias instability | 1.5 °/h | `gyro.bias_instability: 1.5 deg/h` | Gauss-Markov σ = 1.6 °/h |
| Gyro bias correlation time | Allan minimum ~600 s | `gyro.bias_correlation_time: 300 s` | Gauss-Markov τ = 600 s / 1.89 |
| Roll/pitch accuracy | 0.25° static, 0.5° dynamic | `orientation.roll_pitch_stddev: 0.167 deg` | orientation error σ, 0.5° as a 3σ bound |
| Heading accuracy (AHRS) | 0.5° static, 2° dynamic | `orientation.heading_stddev: 0.667 deg` | orientation error σ, 2° as a 3σ bound |

Not modelled: scale-factor error, temperature effects, accel/gyro range
saturation (±4–16 g, ±250–1000 °/s), magnetometer.

### Values not from the spec sheets

These aren't printed as numbers in the spec sheets and are tagged in the
configs. Revisit them once there is real sensor data.

**Rule:** where something is unknown or can't be defended, choose the cleaner
option. A sim noisier than the real sensor would throw off LIO-SAM for reasons
the kart never sees, while a slightly clean sim only makes tuning a little
optimistic.

**Exception: max range.** CARLA has no reflectivity, so every ray returns to the
full range, but the Airy only reaches 60 m on bright targets. Range uses the
manual's dark-target (10%) figures instead: 40 m central, 30 m outer.

**Backed by another source**
- **Ring 0 is the lowest beam.** RoboSense's
  [rs_driver](https://github.com/RoboSense-LiDAR/rs_driver) (`chan_angles.hpp`,
  `genUserChan`) numbers rings by ascending vertical angle, and has an Airy Lite
  loader.
- **Lidar accuracy is 1σ.** RoboSense states Airy accuracy as "1cm@1σ" and
  resellers quote these Airy Lite figures as 1σ.
- **IMU rate 100 Hz.** The default `imu_data_rate` in MicroStrain's
  [ROS driver params](https://github.com/LORD-MicroStrain/microstrain_inertial_driver_common/blob/main/config/params.yml).
- **Dynamic orientation accuracies (0.5°, 2°) rather than static.** The
  datasheet footnotes them as "automotive conditions", which is what a drive is.

**Derived from the datasheet with standard methods**
- **Bias drift** is a first-order Gauss-Markov process. Its σ is the datasheet
  bias instability × 0.664 / 0.618: the datasheet number is the Allan floor /
  0.664 (IEEE 952 convention), and a Gauss-Markov process's Allan deviation
  peaks at 0.618σ. Its τ is the Allan minimum's averaging time / 1.89, where a
  Gauss-Markov Allan curve peaks
  ([Li, Du, Zhai 2016](https://download.atlantis-press.com/article/25854246.pdf)).
  The minima (~20 s accel, ~600 s gyro) are read by eye off the plots.
- **White noise at 100 Hz** is read off the Allan plots at τ = 0.01 s (accel
  ~150 µg, gyro ~75 °/h). That is below noise density × √rate (300 µg, 85 °/h):
  the curves flatten at short τ, so the CV7's internal filtering makes each
  sample quieter than the density alone predicts. The override only holds at
  100 Hz.

**Judgment calls with no source**, each set to the clean side
- **Turn-on bias and orientation accuracy as 3σ bounds.** The datasheet doesn't
  say whether these are 1σ or limits. Reading them as limits gives a third of
  the error.
- **Orientation error τ = 10 s**, about the length of a manoeuvre. AHRS errors
  come mainly from accelerations and magnetic disturbance while driving, which
  change on that scale. With σ fixed, τ changes how the error moves, not how big
  it is, so neither direction is clearly cleaner.
- **White noise read off the Allan plots** instead of the noise-density formula.
  The plot gives half the accel noise; it is the datasheet's own measurement,
  and the cleaner of the two.
- **`dropout_rate: 0`.** Real misses come from dark, shiny or glass surfaces,
  which CARLA doesn't model. There is no figure to base a rate on.
- **`intensity_scale: 255`** only puts CARLA's 0–1 intensity in the Airy's 0–255
  range. LIO-SAM and NDT don't use intensity, so this mainly affects rviz
  colouring.
- **`beams.tolerance_deg: 0.1`.** 0.1° is 7 cm of height at 40 m, so rings stay
  sharper than the range noise. It needs CARLA's beams to match exactly.
- **Per-point `time`** has one CARLA tick (10 ms) of resolution; the real sensor
  stamps each 2.7 ms packet.
