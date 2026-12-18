"""Export the matched Phase 28 seed-4 return drives as self-contained JSON."""
import argparse
from dataclasses import asdict, replace
import json
from pathlib import Path
from tempfile import NamedTemporaryFile

from atlas.control import PathFollower
from atlas.evaluation import get_scenario, run_localization
from atlas.evaluation.harness import _plan, _start_pose
from atlas.saved_run import load_run


def build_run(scenario, seed, heading, run_id):
    world, _, _, path = _plan(scenario)
    samples = []
    result = run_localization(
        scenario, seed, 800, 2, beam_selection="widest_pair", likelihood_scale=6.0,
        include_drive_metrics=True, initial_heading=heading, trace=samples, trace_observations=True,
    )
    events = [{"kind": "start", "time_s": 0.0}]
    for sample in samples:
        reason = sample.pop("stop_reason")
        if reason is not None:
            events.append({"kind": reason, "time_s": sample["time_s"]})
    return {
        "format": "atlas.saved_run", "version": 1, "id": run_id,
        "units": {"distance": "m", "angle": "rad", "time": "s"},
        "config": {"scenario": scenario.name, "seed": seed, "dt_s": scenario.dt,
                   "particles": 800, "beams": 2, "beam_selection": "widest_pair", "likelihood_scale": 6.0,
                   "wheel_scales": [scenario.wheel_scale_left, scenario.wheel_scale_right],
                   "lidar_sigma_m": scenario.lidar_sigma, "goal_tolerance_m": PathFollower().goal_tolerance},
        "world": asdict(world), "plan": path, "initial_true_pose": [*path[0], heading],
        "samples": samples, "events": events, "metrics": result.metrics,
    }


def write_run(data, path):
    path.parent.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile(dir=path.parent, delete=False) as temp:
        pending = Path(temp.name)
    try:
        pending.write_text(json.dumps(data, separators=(",", ":"), allow_nan=False) + "\n", encoding="utf-8")
        load_run(pending)
        pending.replace(path)
    finally:
        pending.unlink(missing_ok=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()
    outbound = get_scenario("localization")
    inbound = replace(outbound, start=outbound.goal, goal=outbound.start)
    for source, path in (("native", _plan(inbound)[-1]), ("west", _plan(outbound)[-1][::-1])):
        run_id = f"return-seed4-{source}"
        target = args.output_dir / f"{run_id}.json"
        write_run(build_run(inbound, 4, _start_pose(path).theta, run_id), target)
        print(target)
