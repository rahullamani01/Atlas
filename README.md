# Atlas (Project ATLAS)

Autonomous Navigation and Learning System: a simulation-based mobile robot
project in Python (motion model, planning, control, sensing, localization).

## Status

| Phase | Scope | State |
|---|---|---|
| 0 | Geometry utilities, conventions, project scaffold | complete |
| 1 | Differential-drive kinematics and motion simulation | complete |
| 2 | Occupancy grids, Dijkstra, A* path planning | complete |
| 3 | PID control and closed-loop path following | complete |
| 4 | LiDAR simulation and range uncertainty | complete |
| 5 | Odometry and particle-filter localization | complete |
| 6 | Dynamic obstacles and recovery | complete |
| 7 | Evaluation and metrics | complete |
| 8 | Integrated autonomy | complete |
| 9 | Kidnapped-robot relocalization | complete |
| 10 | Occupancy mapping and map repair | complete |
| 11 | Pose-graph SLAM and loop closure | complete |
| 12 | Online pose-graph correction during navigation | complete |
| 13 | Next-best-view exploration of an unknown map | complete |
| 14 | Paired localization study under wheel-calibration error | complete |
| 15 | Localization with fewer LiDAR returns per filter update | complete |
| 16 | Two-return localization: scan order vs widest angular separation | complete |
| 17 | Two-return likelihood weighting and true arrival distance | complete |
| 18 | Replay-controlled comparison of filter settings | complete |
| 19 | Two-return localization on complete route recordings | complete |
| 20 | Early and later localization error on the same replay | complete |
| 21 | Effect of wheel calibration on late localization error | complete |
| 22 | Closed-loop navigation with calibrated two-return localization | complete |
| 23 | Closed-loop navigation under intermediate wheel biases | complete |
| 24 | Effect of swapping which wheel reads high | complete |
| 25 | Wheel bias on outbound and return routes | complete |
| 26 | Return navigation on replanned vs reversed outbound paths | complete |
| 27 | Return path and initial heading varied independently | complete |
| 28 | Step-by-step diagnosis of matched return drives | complete |
| 29 | Transfer of return-plan outcomes to a reflected obstacle layout | complete |
| 30 | Global relocalization enabled vs alert-only after a pose jump | complete |
| 31 | Versioned saved-run format and two dashboard examples | complete |
| 32 | Offline replay dashboard with a recorded navigation replan | complete |

**Replay a drive:** Run `PYTHONPATH=src python3 scripts/build_replay_dashboard.py`
and open `experiments/plots/atlas-replay.html` in a browser. The file works
offline. Choose **Integrated navigation · obstacle replan** and jump to
**4.05 s · replan**. Step back one frame to compare the route before the
obstacle appeared. The other recordings show a collision and a true finish.
See the [saved-run contract and reproduction commands](docs/saved-run-v1.md).

After the same unobserved pose jump, all five seeds detected loss in 0.35 s.
With global relocalization enabled, all five reached the true goal tolerance;
with the alert alone, none did. [Phase 30 results](docs/roadmap.md#phase-30--recovery-after-a-pose-jump).

With right-high wheel bias, the reversed outbound plan collided on all five
seeds at both headings on both maps. The replanned return also became less
reliable on the reflected map.
[Phase 29 measurements](docs/roadmap.md#phase-29--second-map-transfer).

On the replanned return, seed 4's two true trajectories were first 0.10 m
apart at 6.25 s. One drive later collided with 8.91 m of localization error;
the other stopped 0.099 m from the goal.
[Phase 28 traces and reproduction commands](docs/roadmap.md#phase-28--tracing-the-first-divergence).

With 1% right-high wheel bias, the reversed outbound path produced five
collisions in five drives at **both** tested headings. The replanned return
produced one in five at each heading.
[Phase 27 results and reproduction commands](docs/roadmap.md#phase-27--return-path-and-initial-heading).

On the same return journey, reversing the outbound waypoints instead of
replanning changed right-high 1% wheel-bias collisions from **1/5 to 5/5**.
[Phase 26 results and reproduction commands](docs/roadmap.md#phase-26--choice-of-return-path).

Swapping start and goal changed navigation outcomes even with exact wheel
calibration: **5/5** outbound drives finished within 0.10 m without collision,
versus **3/5** return drives. All ten reported arrival.
[Phase 25 results and reproduction commands](docs/roadmap.md#phase-25--outbound-and-return-routes).

At 1% opposing wheel bias, a high-reading left wheel produced no collisions
but only **2/5 true finishes**; a high-reading right wheel produced **0/5**
and four collisions on the same route and seeds.
[Phase 24 results and reproduction commands](docs/roadmap.md#phase-24--swapping-wheel-bias-direction).

At opposing wheel biases of 0%, 0.25%, 0.50%, 0.75% and 1%, the two-return
filter finished within 0.10 m of the true goal without collision on **5, 4,
4, 3 and 0 of five drives**, respectively.
[Phase 23 results and reproduction commands](docs/roadmap.md#phase-23--residual-wheel-bias).

With exact wheel calibration, the two-return filter steered to within 0.10 m
of the true goal without a collision on **5/5** seeds. With opposing 1% wheel
bias it did so on **0/5**. [Phase 22 results and reproduction commands](docs/roadmap.md#phase-22--closed-loop-calibration).

On the same five full-route recordings, correcting the simulated wheel scales
lowered mean position RMS after 19 seconds from **0.642 m to 0.090 m**.
All five seeds improved. [Phase 21 results and reproduction commands](docs/roadmap.md#phase-21--wheel-calibration-on-fixed-recordings).

On the complete route, the widest-pair filter averaged **0.080 m** position
RMS over the first 19 seconds and **0.642 m** over the remaining 40 seconds.
Later error exceeded early error on all five seeds.
[Phase 20 measurements and reproduction commands](docs/roadmap.md#phase-20--early-and-later-replay-error).

On five complete drives recorded with 60 returns, the widest pair at scale
6.0 had the lowest mean position RMS among the six two-return settings:
**0.531 m**, compared with **6.363 m** for scan order at scale 0.2.
The 60-return filter that actually steered the robot scored **0.084 m**.
[Phase 19 measurements and reproduction commands](docs/roadmap.md#phase-19--full-route-replay).

Phase 17 tested whether giving two LiDAR returns more weight could recover
navigation. With the widest pair, increasing the likelihood scale from 0.2
to 6.0 lowered mean position RMS from 0.925 m to 0.128 m. Four of five
drives still collided; the fifth reported arrival 0.218 m from the goal,
outside the controller's 0.10 m tolerance when scored against truth.
[Results and reproduction commands](docs/roadmap.md#phase-17--weighting-two-returns).

Phase 18 replayed one recorded drive through every filter setting, so each saw
identical wheel commands, LiDAR scans and scoring horizon. The reference filter
reproduced its live score exactly on all five seeds. On shared data, the widest
pair at scale 6.0 still held **0.109 m mean position RMS** versus **0.946 m**
for scan order, confirming that Phase 17's localization gain was not an
artifact of different trajectories. Replay measures estimation only; all five
recorded drives had already collided.
[Results and reproduction commands](docs/roadmap.md#phase-18--replaying-one-drive-through-every-filter).

Phase 16 tested one explanation for Phase 15's collisions: the first and last
valid returns in a circular scan can point in nearly the same direction.
Choosing the most widely separated pair instead still produced **five
collisions in five drives** on the same route.
[Paired results and reproduction commands](docs/roadmap.md#phase-16--choosing-two-returns).

Phase 15 varies how many valid LiDAR returns the particle filter scores.
With an eight-return budget, all five drives reached the goal, with mean
position RMS of 0.106 m (60-return reference: 0.084 m). With two returns,
all five collided before reaching the goal.
[Protocol and results](docs/roadmap.md#phase-15--particle-filter-beam-budget).

Phase 14 measures odometry and particle-filter error on the same drives. With
calibrated wheels, odometry was more accurate. With 1% opposing wheel-scale
error, mean position RMS was `11.39 m` for odometry and `0.084 m` for the
filter. All 15 drives across five seeds and three bias levels reached the goal
without collisions. See the [experiment and reproduction commands](docs/roadmap.md#phase-14--wheel-calibration-error)
and [per-run results](experiments/studies/wheel_scale.json).

Phase 8 closed the loop on the estimated pose. The particle filter drives the
supervisor, and the same estimate interprets LiDAR returns against the dynamic
map, so localization, detection, replanning and control run together. In the
integrated scenario the robot detects a new block, replans once and reaches the
goal with zero collisions, `0.091 m` filter RMS and `0.06 m` final error.

Phase 9 adds the missing failure mode. A map-consistency monitor notices that
the scan no longer fits the estimate, a coarse-to-fine scan match proposes global
poses, several hypotheses are accumulated over an in-place rotation, and the
winner reseeds the filter before navigation resumes. The kidnapped run detects
the displacement in `0.35 s`, reacquires the pose in `2.35 s`, and finishes with
`0.092 m` post-recovery RMS and zero collisions.

Phase 10 removes the “known and static map” assumption. A `LogOddsMap` fuses
LiDAR at the particle-filter estimate: free rays lower log-odds and erase
phantom obstacles, while endpoint hits raise them and add obstacles the prior
missed. A `MappingNavigator` plans on the evolving map, replans when new
evidence blocks the route or removes a phantom, and the filter rebuilds its
likelihood field whenever the map changes. The `slam` scenario starts from a
prior with one phantom obstacle and one missing block; the run repairs `91.9%`
of the observable prior surface errors in `~60 s` with zero collisions,
`0.101 m` filter RMS and `0.064 m` final error.

Phase 11 adds the missing back-end. Wheel odometry, scans and filter estimates
from a run feed a pose graph: consecutive nodes are tied by odometry, and a
return to an old place is verified by scan matching against the prior map and
added as a loop closure. Gauss-Newton spreads the closure over the chain, and
the occupancy map is rebuilt from the corrected poses. On the `loop` scenario
the graph detects `10.7` closures, cuts node-level trajectory error from
`0.99 m` to `0.19 m` (81% reduction), and lowers observed-surface map error
from `257` to `69` cells, with zero collisions.

Phase 12 makes that correction an event inside the run. The same back-end runs
during navigation; when the first loop closure is verified, the graph is
optimised mid-drive, the live map is rebuilt from the corrected poses, odometry
and the particle filter are reset to the corrected node, and the navigator
replans and continues to a second goal. On the `online` scenario the correction
fires at `23.8 s` and moves the chain by `1.32 m`, cutting pre-closure node RMS
from `0.72 m` to `0.16 m` (77%); the robot then drives on the repaired map and
finishes `0.031 m` from the second goal with zero collisions.

Phase 13 removes the last assumption: that the map is known in extent. The
`explore` scenario starts from an empty prior where every cell is unknown, and
a next-best-view policy scores a coarse lattice of candidate cells by the
unknown area within LiDAR range divided by the A* travel cost. Unknown cells
are free to the planner, so the robot walks out of the observed region;
unreachable targets are blacklisted and replaced. Across seeds 0-2 it reached
the 95% observed-map target in `111 s`, visited `18.3` viewpoints, covered
`96.2%` of truly free space, and finished with zero collisions, `0.095 m`
filter RMS and `340` cells of observed-surface map error.

> **Verification note:** Phases 0-13 have been verified with their own tests,
> demo and three-seed benchmark. Phase 10
> now reports both a repair ratio (fraction of prior-error cells fixed) and a
> net map-error count; see `docs/mathematics.md` §19.5-19.6 for why the net
> count can rise above a near-perfect prior.

## Layout

```text
src/atlas/
├── geometry.py                  # angles, distance, transforms
├── robot/
│   ├── differential_drive.py    # pose, wheel <-> twist, motion integration
│   └── odometry.py              # dead reckoning with wheel-scale error
├── planning/
│   ├── grid.py                  # occupancy grid, inflation, neighbours
│   └── search.py                # Dijkstra, A*, heuristics, path reconstruction
├── control/
│   ├── pid.py                   # PID with clamps and anti-windup
│   └── path_follower.py         # carrot chasing with PID heading control
├── sensors/
│   └── lidar.py                 # 2D ray casting, field of view, range noise
├── localization/
│   ├── likelihood_field.py      # distance-to-obstacle field
│   ├── particle_filter.py       # motion/measurement models, resampling, residual
│   └── relocalization.py        # lost detection, global search, hypothesis bank
├── perception/
│   └── obstacle_detector.py     # map-inconsistent returns, evidence, clearance
├── mapping/
│   ├── occupancy_map.py         # log-odds occupancy, ray integration, map error
│   └── navigator.py             # plan/replan against the evolving map
├── recovery/
│   └── supervisor.py            # replanning, recovery state machine, resume
├── slam/
│   ├── pose_graph.py            # nodes, relative constraints, Gauss-Newton
│   ├── scan_matcher.py          # correlative pose search on a distance field
│   ├── loop_closure.py          # proximity candidates and map verification
│   └── slam.py                  # collect run, close loops, rebuild the map
├── exploration/
│   └── viewpoint.py             # unknown-area gain, lattice, next-best-view score
├── evaluation/
│   ├── metrics.py               # RMS, cross-track, summaries, metric dataclasses
│   ├── scenarios.py             # named scenario registry and validation
│   └── harness.py               # runners and integrated/relocalization/mapping/SLAM/exploration traces
└── simulation/
    ├── world.py                 # boundaries and rectangular obstacles
    └── simulator.py             # timestep loop, collisions, trajectory log
tests/                           # regression tests across geometry, motion, planning, control, sensing, localization, perception, mapping, recovery, integration, relocalization, SLAM, exploration, evaluation
scripts/
├── phase1_demo.py               # kinematics and integration-error experiments
├── phase2_demo.py               # Dijkstra vs A* on an inflated grid
├── phase3_demo.py               # P-only vs PID closed-loop tracking
├── phase4_demo.py               # LiDAR scans at four poses, clean vs noisy
├── phase5_demo.py               # odometry vs particle-filter localization
├── phase6_demo.py               # reactive vs blind navigation with a new obstacle
├── phase8_demo.py               # estimate-driven detection, replanning and recovery
├── phase9_demo.py               # kidnap detection, global search and recovery
├── phase10_demo.py              # map repair, replanning and map-error timeline
├── phase11_demo.py              # loop closure, graph convergence and ATE
├── phase12_demo.py              # online correction and continued driving
├── phase13_demo.py              # next-best-view exploration of an unknown map
└── evaluate.py                  # Phase 7-13 scenario suite with JSON/CSV export
docs/
├── design_decisions.md
├── mathematics.md               # derivations for kinematics, search, control, sensing, localization, recovery, integration, relocalization, mapping, SLAM, exploration, evaluation
└── handoff.md                   # project state and next-stage plan
```

## Setup

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -e ".[dev]"
pytest
```

## Demos

```bash
python scripts/phase1_demo.py
python scripts/phase2_demo.py
python scripts/phase3_demo.py
python scripts/phase4_demo.py
python scripts/phase5_demo.py
python scripts/phase6_demo.py
python scripts/phase8_demo.py
python scripts/phase9_demo.py
python scripts/phase10_demo.py
python scripts/phase11_demo.py
python scripts/phase12_demo.py
python scripts/phase13_demo.py
python scripts/evaluate.py
```

- **Phase 1:** straight line, in-place rotation, and integration error against
  the exact solution, plus circle and collision plots.
- **Phase 2:** builds an 80 × 80 occupancy grid, plans with Dijkstra and A*,
  and reports cost, expanded cells and runtime. Plot:
  `experiments/plots/phase2_planning.png`.
- **Phase 3:** plans the same map, then follows the path at 20 Hz with P-only
  and PID heading control under a wheel bias. Reports time, final error,
  cross-track and heading RMS, control effort and collisions. Plot:
  `experiments/plots/phase3_tracking.png`.
- **Phase 4:** scans the same map from four poses with a 360° LiDAR, showing
  occlusion, misses and Gaussian range noise. Plot:
  `experiments/plots/phase4_lidar.png`.
- **Phase 5:** drives the Phase 3 route under a 1% wheel-scale mismatch, using
  the particle-filter estimate for control. Compares odometry drift with the
  fused estimate and shows recovery from offset priors. Plot:
  `experiments/plots/phase5_localization.png`.
- **Phase 6:** drops a new block on the route mid-run and compares reactive
  navigation against a blind baseline. Reports detection, replanning, collisions
  and goal distance, and shows the dynamic obstacle map growing. Plot:
  `experiments/plots/phase6_recovery.png`.
- **Phase 7:** runs all twelve scenarios over several seeds and prints aggregate
  tables (mean/std/min/max) for kinematics, planning, tracking, localization,
  recovery, integrated autonomy, relocalization, mapping, loop closure, online
  correction and exploration. `--scenario`, `--seeds`, `--json` and `--csv`
  select subsets and export results.
- **Phase 8:** runs the recovery scenario on the particle-filter estimate and
  the live dynamic map. Compares against the ground-truth run, reports filter
  error, collisions, replans and detection, and shows the map growing. Plot:
  `experiments/plots/phase8_integrated.png`.
- **Phase 9:** teleports the robot mid-route without telling odometry. Detects
  the map mismatch, rotates in place while a coarse-to-fine global search
  accumulates pose hypotheses, reseeds the filter and resumes navigation.
  Reports detection latency, recovery time, pre/post error and the recovery
  timeline. Plot: `experiments/plots/phase9_relocalization.png`.
- **Phase 10:** starts from a prior map with a phantom obstacle and a missing
  block. Integrates LiDAR into a log-odds occupancy map, removes the phantom,
  adds the real block, replans when the repaired map invalidates the route, and
  reports observed-surface map error before and after repair. Plot:
  `experiments/plots/phase10_mapping.png`.
- **Phase 11:** drives a route that returns near its start, builds a pose graph
  on the drifting odometry chain, verifies loop closures against the prior map,
  optimises with Gauss-Newton and rebuilds the map. Reports node-level ATE
  before and after, graph cost, closure count and map error. Plot:
  `experiments/plots/phase11_loop_closure.png`.
- **Phase 12:** runs the same loop but corrects mid-drive. The first verified
  closure optimises the graph, rebuilds the live map, resets odometry and the
  particle filter to the corrected node, and the robot continues to a second
  goal on the repaired map. Reports closure step and time, correction magnitude,
  pre/post ATE, map error and final error. Plot:
  `experiments/plots/phase12_online_slam.png`.
- **Phase 13:** starts with an empty prior, so every cell is unknown. Scores a
  coarse lattice of viewpoints by unknown area within LiDAR range per unit of
  travel, drives to the best reachable one, and re-scores after each arrival.
  Unknown cells are free to the planner and unreachable targets are blacklisted.
  Stops when the observed map fraction reaches the coverage target. Reports
  coverage, free-space coverage, viewpoints, collisions, map error and filter
  RMS. Plot: `experiments/plots/phase13_exploration.png`.

## Motion model in brief

Given wheel angular velocities `omega_l`, `omega_r`, wheel radius `r` and
separation `L`:

```text
v = r (omega_r + omega_l) / 2
w = r (omega_r - omega_l) / L
```

Drive the robot with either form:

```python
from atlas.robot.differential_drive import DifferentialDriveRobot, Pose

robot = DifferentialDriveRobot(pose=Pose(0, 0, 0))
robot.step_wheels(omega_l=10.0, omega_r=10.0, dt=0.05)  # forward
robot.step(v=0.5, w=0.0, dt=0.05)                       # same, as a twist
```

## Planning in brief

```python
from atlas.planning import OccupancyGrid, a_star
from atlas.simulation.world import RectObstacle, World

world = World(20, 20, [RectObstacle(6, 0, 7, 14)])
grid = OccupancyGrid.from_world(world, resolution=0.25, inflate_radius=0.2)

start = grid.world_to_cell(1.0, 1.0)
goal = grid.world_to_cell(18.0, 18.0)

result = a_star(grid, start, goal)   # octile heuristic, 8-connected
if result.found:
    print(result.cost * grid.resolution, "metres", len(result.path), "waypoints")
```

## Control in brief

```python
from atlas.control import PID, PathFollower
from atlas.planning import a_star
from atlas.robot.differential_drive import Pose

result = a_star(grid, start, goal)
path = [grid.cell_to_world(cell) for cell in result.path]

follower = PathFollower(
    lookahead=0.5,
    heading_pid=PID(kp=2.0, ki=0.2, kd=0.05, output_limit=1.5),
)
command = follower.compute(Pose(1.125, 1.125, 0.0), path, dt=0.05)
print(command.v, command.w)          # m/s, rad/s
```

## Sensing in brief

```python
import math

from atlas.sensors import Lidar
from atlas.robot.differential_drive import Pose

lidar = Lidar(max_range=8.0, fov=2 * math.pi,
              angle_increment=math.pi / 180,
              range_sigma=0.03, seed=7)
scan = lidar.scan(world, Pose(2.0, 2.0, 0.0))

print(scan.ray_count, scan.hits, scan.ranges.min())
print(scan.points().shape)           # world-space hit points, (N, 2)
```

## Localization in brief

```python
from atlas.localization import ParticleFilter
from atlas.robot.odometry import Odometry

odometry = Odometry(left_scale=0.99, right_scale=1.01)
pf = ParticleFilter(grid, n_particles=800, max_beams=60,
                    likelihood_scale=0.2, seed=4)
pf.initialize(Pose(1.125, 1.125, 0.0), position_std=0.10, heading_std=0.05)

odometry.update_wheels(omega_l, omega_r, dt=0.05)
v, w = odometry.wheel_speeds_to_twist(omega_l, omega_r)

pf.predict(v, w, 0.05)
pf.update(lidar.scan(world, robot.pose))
pose = pf.estimate()                 # weighted mean, circular heading
print(pose.x, pose.y, pose.theta)
```

## Recovery in brief

```python
from atlas.perception import DynamicObstacleMap
from atlas.recovery import NavigationSupervisor

# Perception owns a copy of the known grid and grows it from surprise returns.
detector = DynamicObstacleMap(grid, clearance=0.30)
supervisor = NavigationSupervisor(grid, goal_cell, detector=detector)
supervisor.plan(pose)                # False if the goal is already unreachable

while not (supervisor.goal_reached or supervisor.failed):
    scan = lidar.scan(world, robot.pose)
    command = supervisor.step(pose, scan, dt=0.05)   # replans when blocked
    robot.step(command.v, command.w, dt=0.05)
    pose = pf.estimate()

print(supervisor.state, supervisor.replan_count, len(supervisor.detected_cells))
# a scan/backup recovery ends in NavState.FAILED with a zero command,
# never in a collision
```

## Integrated autonomy in brief

```python
from atlas.evaluation import get_scenario, simulate_integrated

trace = simulate_integrated(get_scenario("integrated"), seed=0)

print(trace.metrics.reached, trace.metrics.collisions)
print(trace.metrics.filter_rms, trace.metrics.replans)
# 1.0 0
# 0.0907 1
```

The trace also contains the trajectory, per-step odometry/filter errors, the
detected cells and the supervisor events, so the same run can be plotted or
scored without a second implementation.

## Relocalization in brief

```python
from atlas.localization import LocalizationMonitor, Relocalizer

monitor = LocalizationMonitor(residual_limit=0.5, patience=8)
relocalizer = Relocalizer(grid, max_beams=60)

residual = pf.scan_residual(scan)          # mean scan-to-map distance
if monitor.update(residual):               # sustained inconsistency
    relocalizer.search(scan)               # coarse-to-fine global match
    for _ in range(40):                    # rotate in place
        relocalizer.observe(scan, dtheta=0.6 * dt)
    best = relocalizer.best()              # lowest accumulated residual
    pf.initialize(best.pose, position_std=0.10, heading_std=0.03)
    supervisor.resume(pf.estimate())       # clear dynamic map and replan
```

A single scan is ambiguous, so the relocalizer keeps several spatially
separated candidates and scores each one over the whole rotation. The dynamic
map is cleared on resume because cells confirmed in the old pose frame are no
longer trustworthy.

## Mapping in brief

```python
from atlas.evaluation import get_scenario, simulate_mapping

trace = simulate_mapping(get_scenario("slam"), seed=0)

print(trace.metrics.prior_map_error, trace.metrics.final_map_error)
print(trace.metrics.added_cells, trace.metrics.removed_cells)
print(trace.metrics.map_repair_ratio, trace.metrics.replans)
```

`LogOddsMap` is a log-odds grid seeded from the prior. Each beam lowers the
log-odds of every cell it crosses and raises the log-odds at its endpoint, so
one update both grows free space and corrects stale occupied cells. The
navigator plans on the resulting inflated grid; it replans immediately when
added evidence blocks the current route and periodically when removed evidence
makes the route needlessly long. `ParticleFilter.replace_grid()` rebuilds the
measurement field after each map change so localization is scored against the
map the robot actually has.

## Evaluation in brief

```python
from atlas.evaluation import aggregate, get_scenario, run_suite

# Eleven scenarios, three seeds: 33 runs, no shared mutable state between runs.
results = run_suite(seeds=(0, 1, 2))
summary = aggregate(results)

print(summary["tracking_pid"]["cross_track_rms"].mean)
print(summary["localization"]["filter_rms"].as_dict())
# {'count': 3, 'mean': 0.0845, 'std': 0.0004, ...}
```

```bash
python scripts/evaluate.py --scenario planning --seeds 0 1 2
python scripts/evaluate.py --json experiments/results/phase7_metrics.json
```

Full derivations, error analysis and assumptions are in
[docs/mathematics.md](docs/mathematics.md).
