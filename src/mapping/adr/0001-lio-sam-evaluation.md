# ADR 0001: How we measure LIO-SAM's accuracy

- **Status:** proposed (accepted when its PR merges)
- **Date:** 2026-12-12
- **Owner:** Mapping & Localization

## Context

Localization relies on the maps LIO-SAM builds, so we need to know how accurate they are, in numbers we can compare between runs and with the LIO-SAM paper.

CARLA records the car's true path (the ground truth). A mapping run therefore gives two descriptions of the same drive:

| File | Path | Zero point |
|---|---|---|
| `lio_sam_optimized_trajectory.tum` | LIO-SAM's estimate after loop closure (the map is built from it) | the car's start |
| `lio_sam_trajectory.tum` | LIO-SAM's live estimate: each pose as it was at that moment, not corrected afterwards | the car's start |
| `ground_truth_trajectory.tum` | the truth | the CARLA town's origin |

Since #162 all three follow the same point on the car, `base_link`. They still differ in zero point, direction and number of poses, so they can't be subtracted directly.

## Decision

Our own small script, `map_generation/evaluate_run.py`, compares them in four steps:

1. **Pair** each LIO-SAM pose with the ground-truth pose nearest in time, at most 5 ms apart.
2. **Align** LIO-SAM's path to the ground truth with **one turn and one slide** for the whole path.
3. **Measure** the distance between each pair, in xy.
4. **Report** these:

| Metric | What it tells us | LIO-SAM paper |
|---|---|---|
| **RMSE, best fit** (headline) | how well the path's shape matches the truth | 0.96 m (Park, against GPS) |
| RMSE, first pose | how far each point is from where it really is, when only the start is lined up | not reported |
| End-to-end | the gap when a loop returns to its start | 0.04 to 0.17 m |
| Time per scan | whether it keeps up with the 10 Hz LiDAR (100 ms) | 42 to 101 ms |

The optimized path is the main result. The live path is reported next to it.

`map_bag` runs it after every CARLA bag. To redo one run: `ros2 run ap1_mapping evaluate_run <run folder>/results`.

## How it works

### 1. Pair by time (`associate`)
Ground truth has a pose every 10 ms and LIO-SAM far fewer, so row 5 of one file isn't the same moment as row 5 of the other. For each LIO-SAM pose we take the nearest ground-truth pose, and drop it if that's more than 5 ms away (half a ground-truth step).

### 2. Align: one turn and one slide
LIO-SAM doesn't know where in the town it started or which way it faced, so that difference isn't an error. We remove it with a rotation and a shift. The whole path gets the same ones. They can't bend or stretch it, so **what's left over is LIO-SAM's real error**.

Only the heading is turned, never the tilt: the IMU tells LIO-SAM which way is down, so a tilted path is a real error.

**First pose (`align_first_pose`).** Put the first pose exactly on the ground truth's:
- turn = true heading − estimated heading, at the first pose
- slide = true first point − estimated first point after turning

**Best fit (`align_best_fit`).** Use every pose, for the lowest possible RMSE:
1. Measure every point from the middle (average) of its own path. Only the turn is left to find.
2. Find the turn. For one pair, `e` (LIO-SAM) and `g` (truth): rotate both until `e` lies on the x-axis. The angle `g` then has is the turn.
3. Slide the middle of LIO-SAM's path, after turning, onto the middle of the true path.

Step 2 in numbers, with `e = (10, 2)` and `g = (7.66, 6.73)`. Rotating `g` back by `e`'s angle needs that angle's cos and sin, which are `e`'s sides divided by its length: 10/10.2 and 2/10.2. The length makes both results bigger by the same factor and doesn't change the angle, so the code leaves it out:

$$
\begin{aligned}
\text{same} &= e_x g_x + e_y g_y = 10 \cdot 7.66 + 2 \cdot 6.73 = 90 && (g\text{'s } x \text{ after rotating} \times 10.2) \\
\text{turned} &= e_x g_y - e_y g_x = 10 \cdot 6.73 - 2 \cdot 7.66 = 52 && (g\text{'s } y \text{ after rotating} \times 10.2) \\
\text{turn} &= \operatorname{arctan2}(52, 90) = 30°
\end{aligned}
$$

For the whole path, `same` and `turned` are summed over all pairs before taking the angle. Points far from the middle give larger numbers and count more, which is what we want: near the middle, a few centimetres of error swings the angle a lot.

### 3. One number: RMSE (`errors_xy`, `rmse`)
Square the distances, average them, take the root. The result is in metres, and large misses count more.

The best-fit RMSE is also split by driving direction (`split_by_heading`): **sideways** (am I in my lane?) and **forward/back** (am I stopping in the right place?). They add up like the sides of a right triangle: RMSE² = forward² + sideways². We don't split by x and y, because those are only the directions the town is drawn in.

### 4. End-to-end (`end_to_end`)
The distance between the first and last pose of a closed loop. The paper assumes the car stops exactly where it started. Our CARLA drives stop up to about 1 m away, so we report three values:

| Value | Meaning | Example |
|---|---|---|
| `paper` | LIO-SAM's start-to-end gap | 1.0 m |
| `ground_truth_gap` | the real gap | 0.8 m |
| `corrected` | the difference between the two gaps: LIO-SAM's error | 0.2 m |

## Alternatives considered

| Option | Why not |
|---|---|
| **evo** (the usual trajectory tool) | Does pairing, alignment and RMSE, but not end-to-end or time per scan, so we'd need a script anyway. It's also a pip package, and our images install dependencies through rosdep. |
| **First pose as the headline** | Depends on one pose: 1 degree of heading error there puts a point 100 m from the start about 1.7 m off. On our first run, a 0.5 degree difference in the turn caused most of the 1.80 m (best fit: 0.25 m). Kept as a second number because it shows drift. |
| **SVD (Umeyama) for the turn** | The general method, also for 3D. In 2D there's one angle, and the formula above gives the same result (checked on 1,000 noisy paths) with less to understand. |
| **3D error** | The paper ignores z, and xy is what matters most for a ground vehicle. |

## Consequences

- Runs can be compared with each other and, roughly, with the paper. Not exactly: our sensors are simulated and our hardware is different.
- It only works on CARLA bags. Kart bags have no ground truth. A closed loop that stops on its start mark still gives an end-to-end error.
- **Height errors aren't measured.**
- Maps made before #162 hold LiDAR poses, so they need remapping first.
- There's no pass/fail limit yet. That belongs to the CI ticket, once we have real numbers.

## References

- Shan et al. (2020), *LIO-SAM*, Section V: https://arxiv.org/abs/2007.00258
- Umeyama (1991), *Least-squares estimation of transformation parameters between two point patterns*
- evo: https://github.com/MichaelGrupp/evo
