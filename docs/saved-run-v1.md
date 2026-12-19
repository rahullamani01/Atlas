# ATLAS saved-run format, version 1

One UTF-8 JSON document represents one completed localization simulation.
It contains the static world, actual waypoint sequence, selected sensor
observations, state timeline and final benchmark scores. A dashboard can
render it with a JSON parser; it does not need the planner, filter or simulator.

## Read or reproduce the examples

| File | Samples | Last event | Duration | Final true distance |
|---|---:|---|---:|---:|
| [Native heading](../experiments/runs/return-seed4-native.json) | 744 | collision | 37.20 s | 18.6834 m |
| [West heading](../experiments/runs/return-seed4-west.json) | 1,175 | reported_arrival | 58.75 s | 0.0985 m |

Both are seed 4 on Phase 28's replanned return, with 1% right-high wheel
bias. All benchmark metrics and overlapping sample fields match the
[Phase 28 trace](../experiments/studies/return_trace.json.gz). Re-exporting
both files produced byte-identical JSON in the tested environment.

```bash
# From the repo root; inspection uses only the Python standard library.
PYTHONPATH=src python3 -S -m atlas.saved_run experiments/runs/return-seed4-native.json
PYTHONPATH=src python3 -S -m atlas.saved_run experiments/runs/return-seed4-west.json

# To regenerate both examples with the installed Atlas environment:
python scripts/export_saved_runs.py --output-dir experiments/runs
```

## Contract

- Require `format: "atlas.saved_run"` and integer `version: 1`; reject unknown
  versions rather than guessing field meanings. `id` identifies the example.
- `units`: metres, radians and seconds. The world origin is the lower-left
  corner; +x points right, +y up, and positive yaw is counterclockwise from +x.
- `world`: `width`, `height`, and axis-aligned `obstacles` with `xmin`, `ymin`,
  `xmax`, `ymax`. These are physical bounds, not inflated planning cells.
- `plan`: ordered world `[x,y]` waypoints from start to goal.
  `initial_true_pose` is `[x,y,yaw]` at time zero. There is no estimated pose
  or sensor scan at time zero in v1.
- `config`: scenario name, seed, `dt_s`, particle count, beam budget, selector,
  likelihood scale, left/right odometry scales, LiDAR range-noise sigma and
  true goal tolerance. The format is for visualization, not filter restart.
- `samples`: one row per attempted step, first at `dt_s`. `time_s`, `true_pose`
  and `estimated_pose` describe the end of the step. `command_vw` is the
  command applied during that interval (m/s, rad/s); `waypoint_index` is the
  nearest waypoint to the **pre-command estimate**, and `waypoint_xy` is its
  world position. It is not necessarily the controller's lookahead target.
- `lidar_hits` in each sample contains `[bearing_rad, range_m]` for each
  selected valid return from that update, up to the configured beam budget.
  An empty list means no valid returns. Bearings are relative to the forward
  robot axis with positive angles to the left. The localization runner uses a
  centered sensor. To draw a hit from pose `(x,y,yaw)`, add
  `(range*cos(yaw+bearing), range*sin(yaw+bearing))` to `(x,y)`. Choose true
  or estimated pose explicitly; they can differ by metres. Unselected rays
  and misses are not represented.
- `clearance_m`: minimum gap from the circular robot body to an obstacle or
  wall at the **accepted** true pose. On collision the simulator rejects the
  attempted translation, so a positive gap in the terminal frame is valid.
- `events`: a `start` at 0 and a terminal `collision`, `reported_arrival` or
  `step_limit` at the final sample time. V1 covers static localization runs;
  it has no replan or loop-closure event stream.
- `metrics`: the localization benchmark dictionary. `duration` is in seconds;
  `filter_heading_rms_deg` is in **degrees**, an exception retained for
  benchmark compatibility. Position errors and `true_goal_distance` are in
  metres. `reached` is the controller report (0 or 1). To score a true finish,
  require zero `collisions` and `true_goal_distance <= config.goal_tolerance_m`.

## Version 2: integrated-navigation replay

The [seed 0 recording](../experiments/runs/integrated-seed0.json) extends
the timeline with intermediate supervisor events. Their timestamps identify
the end of the step in which they occurred; several may share a frame.
`failed` is also a terminal event. `metrics` contains the integrated
benchmark scores plus `true_goal_distance`; `config` identifies the scenario,
seed, time step, particle count, beam budget and goal tolerance.

`plan` is the initial route from the estimated start cell. A sample's optional
`new_plan` replaces it **on that frame** and persists until the next change;
the waypoint index refers to the active route. An optional `added_obstacle`
rectangle likewise persists from its frame forward. `scan_pose` is the
pre-motion estimated pose used to project the selected hits: this runner
scans before moving, while `estimated_pose` is still the post-update estimate.

At 4.05 s the supervisor detects 30 cells and switches to a 98-waypoint
route. In the viewer the prior route is grey, the active one purple.
To reproduce the recording from the Atlas environment:

```bash
python scripts/export_replan_run.py experiments/runs/integrated-seed0.json
```
