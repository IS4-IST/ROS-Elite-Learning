# Planner tests

Benchmarks the OMPL algorithms of the planner (`build/applications/planner/planner`) on random obstacle scenes for the EC66.

| File | What it does |
| --- | --- |
| `configs.yaml` | All settings, one section per script, each commented |
| `generate_scenes.py` | Makes obstacle scenes, start poses and goals |
| `benchmark_planners.py` | Runs every algorithm on every start/goal pair and logs the results |
| `plot_results.py` | Draws charts from a benchmark run |
| `planning_config.py` | Shared helper that loads and checks `configs.yaml` |

## Setup

```bash
pip install mujoco numpy pyyaml matplotlib
```

Build the planner first. The benchmark calls the built program offline (`--start` given, no `--execute`), so no simulator, twin or ROS needs to be running.

## Usage

Edit `configs.yaml`, then run the three scripts in order (from any folder):

```bash
python3 tests/test_planning/generate_scenes.py
python3 tests/test_planning/benchmark_planners.py
python3 tests/test_planning/plot_results.py
```

Each script takes `--config other.yaml` to use a different settings file, which is handy for a small test run. Relative paths in the config are relative to the config file's folder. `null` means the default described in the comment.

## 1. Generating scenes

`generate_scenes.py` loads `library/models/scene.xml`, which includes the real arm model. It then writes `library/models/test_scene_<ID>_obj<N>_seed<S>.xml`, where N is the number of obstacles and S is the seed that recreates the scene. Each scene includes `scene.xml` and adds fixed boxes, cylinders and spheres. They have no physics: they don't fall or move.

A scene is kept only if:

- **Obstacles are within reach:** the arm can reach each obstacle's centroid.
- **Home is clear:** the obstacles keep the margin from the arm at `home`, stay clear of the base, and don't overlap each other.
- **The workspace stays open:** most points the arm reaches in the empty scene are still reachable (`min_free_fraction`).
- **There are enough starts and goals:** it found the requested number of start poses and goals.

The collision checks work like the planner's. Every moving link must keep the margin from obstacles, the floor and the arm's own links. Link pairs that are close in every pose, like base/link2, are only checked for actual contact.

**Outputs** (in `planning_data/`):

| File | Contents |
| --- | --- |
| `scenes.csv` | One row per scene: obstacles and check results |
| `starts.csv` | Start poses per scene. These are collision-free arm configurations; with `include_home_start`, start 0 is `home` |
| `goals.csv` | Goal poses per scene: flange position (mm), orientation (quaternion and roll/pitch/yaw) and one collision-free joint solution |
| `cases.csv` | Every start × goal pair, with both joint sets and whether the straight joint move between them collides. The benchmark reads this file |
| `generation_config.yaml` | The settings used |

**Goal orientations:** each goal gets a random orientation. The tool axis points within `goal_cone_deg` of straight down, and the rotation about that axis is random. Poses are of the `tcp` site (the flange), in the MuJoCo world frame.

## 2. Running the benchmark

For each case, algorithm and run, `benchmark_planners.py` calls:

```
planner --model <scene> --start <j1..j6> --goal <j1..j6> --algorithm <A> [--attempts N] [--timeout S] [--margin MM]
```

It then reads the planner's printed report. OMPL's own settings are never changed. `attempts`, `timeout_s` and `margin_mm` are passed only if set; otherwise the planner's defaults apply (8 attempts, 2 s, 10 mm).

**What it measures:**

- **Success:** the planner solved it and the path ends within `goal_tolerance_deg` of the goal in every joint.
- **Search time and wall time:**
  - **Search time** is the time the planner reports for OMPL's search.
  - **Wall time** is the whole planner call, including loading the model.
  - **Straight-line cases:** when the straight move is free, the planner returns it without running an algorithm, and the search time is 0.
- **Distinct trajectories,** compared among the successful runs of a case. How they're compared depends on `trajectory_comparison`:
  - **`time` (the default):** each path is timed the way the planner times it, then sampled every `time_step_s`. Two runs are the same if no joint differs by more than `trajectory_tolerance_deg` at any moment, so the same path at a different pace counts as different. The timing uses straight joint segments with a trapezoidal profile at `speed_deg_s` / `acc_deg_s2`, stopping at every waypoint.
  - **`path`:** paths are compared along their length, ignoring pace.
- **Path quality:** joint travel, trajectory duration and the closest approach to any obstacle.

**The timing is rebuilt, not read from the planner.** The planner prints only waypoints, so the benchmark rebuilds the timing itself. At the end it reports how far its rebuilt durations (`duration_rebuilt_s`) are from the planner's own (`duration_s`). A warning above 5% means the speed and acceleration settings don't match the planner, or the planner times paths differently.

**Outputs** (in `results_<date>_<time>/`):

| File | Contents |
| --- | --- |
| `runs.csv` | One row per run: success, times, path statistics, the planner's message and the waypoints as JSON. Written as the benchmark goes, so an interrupted run keeps its data |
| `summary.csv` | One row per scene, start, goal and algorithm: success rate, time statistics, number of distinct trajectories and failure reasons |
| `algorithms.csv` | One row per algorithm, over everything. The same table is printed at the end |
| `benchmark_config.yaml` | The settings used. `plot_results.py` reads it |

Ctrl+C stops the benchmark early and still writes the summaries.

**Run time:** every call reloads the scene, and a search can take up to the timeout. Many scenes × goals × starts × algorithms × runs adds up quickly, and the progress line shows an estimated time remaining. Try a small subset first, using `scenes`, `max_goals_per_scene` and `max_starts_per_scene` in the config.

## 3. Plotting

`plot_results.py` plots the newest `results_*` folder (or `plots.results_dir`) and saves the charts in its `plots/` folder:

| Chart | Shows |
| --- | --- |
| `success_rate` | Success per algorithm, for all cases and for cases that need planning |
| `search_time` | Distribution of search time (log scale), with the timeout marked |
| `time_vs_success` | Median search time against success rate |
| `unique_trajectories` | Distinct trajectories per case |
| `path_quality` | Joint travel, duration and closest approach |
| `success_by_obstacles` | Success against the number of obstacles in the scene |
| `success_by_scene` | Heatmap of success per scene and algorithm |
| `failure_reasons` | Why runs failed |

"Cases that need planning" are start/goal pairs whose straight move collides. Only there does an algorithm actually run, so most charts use only those cases.

## Notes

- **The model must provide these names:** joints `joint1`…`joint6`, a site `tcp` at the flange (with its z axis pointing out of the flange), and a keyframe `home`.
- **Only the model is known:** the scenes contain only what is in the model files, not the real cell.
- **RRT\* and PRM search until the timeout:** they keep improving their path until time runs out. For them, compare path quality rather than search time.