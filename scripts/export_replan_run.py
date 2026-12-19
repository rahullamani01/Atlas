"""Export a recorded integrated-navigation replan for the Phase 32 dashboard."""
import argparse
from dataclasses import asdict
from pathlib import Path

from atlas.control import PathFollower
from atlas.evaluation import get_scenario, simulate_integrated
from atlas.simulation.world import RectObstacle
from export_saved_runs import write_run


def build_replan_run(scenario):
    samples = []
    trace = simulate_integrated(scenario, seed=0, replay_frames=samples)
    plan = samples[0].pop("initial_plan")
    events = [{"kind": "start", "time_s": 0.0}]
    if scenario.inject_step is not None and scenario.inject_step < len(samples):
        frame = samples[scenario.inject_step]
        frame["added_obstacle"] = asdict(RectObstacle(*scenario.inject_rect))
        events.append({"kind": "obstacle added", "time_s": frame["time_s"]})
    for e in trace.events:
        if e.kind not in ("plan", "arrived", "failed"):
            events.append({"kind": e.kind, "time_s": e.step * scenario.dt, "detail": e.detail})
    events.sort(key=lambda e: e["time_s"])
    m = trace.metrics
    terminal = "step_limit"
    if m.collisions:
        terminal = "collision"
    elif m.reached:
        terminal = "reported_arrival"
    elif m.failed:
        terminal = "failed"
    events.append({"kind": terminal, "time_s": m.duration})
    return {
        "format": "atlas.saved_run", "version": 2, "id": "integrated-seed0",
        "units": {"distance": "m", "angle": "rad", "time": "s"},
        "config": {"scenario": scenario.name, "seed": 0, "dt_s": scenario.dt, "particles": 800,
                   "beams": 60, "goal_tolerance_m": PathFollower().goal_tolerance},
        "world": asdict(scenario.world()), "plan": plan, "initial_true_pose": trace.trajectory[0],
        "samples": samples, "events": events,
        "metrics": {**m.as_dict(), "true_goal_distance": m.final_error},
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    write_run(build_replan_run(get_scenario("integrated")), parser.parse_args().output)
