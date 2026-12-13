"""Phase 28: trace the Phase 27 drives and compare matched headings over time."""
from dataclasses import replace
import math
from pathlib import Path

from atlas.evaluation import get_scenario, run_localization
from atlas.evaluation.harness import _plan, _start_pose
from atlas.evaluation.study_cli import run_or_plot


def first_separation(first, second, threshold):
    """First matched post-step sample whose true XY separation reaches threshold."""
    for a, b in zip(first, second):
        distance = math.dist(a["true_pose"][:2], b["true_pose"][:2])
        if distance >= threshold:
            return {"time_s": a["time_s"], "distance_m": distance,
                    "waypoint_indices": [a["waypoint_index"], b["waypoint_index"]]}
    return None


def run_study(seeds: list[int]) -> dict:
    if not seeds or min(seeds) < 0 or len(set(seeds)) != len(seeds):
        raise ValueError("provide distinct, non-negative seeds")
    outbound = get_scenario("localization")
    inbound = replace(outbound, start=outbound.goal, goal=outbound.start)
    paths = {"replanned return": _plan(inbound)[-1], "reversed outbound": _plan(outbound)[-1][::-1]}
    headings = {name: _start_pose(path).theta for name, path in paths.items()}
    runs, pairs = [], []
    threshold = 0.10
    for name in paths:
        for seed in seeds:
            traces = []
            for source, heading in headings.items():
                trace = []
                metrics = run_localization(
                    inbound, seed, 800, 2, beam_selection="widest_pair", likelihood_scale=6.0,
                    include_drive_metrics=True, reverse_plan=name == "reversed outbound",
                    initial_heading=heading, trace=trace,
                ).metrics
                runs.append({"plan": name, "seed": seed, "heading_source": source,
                             "metrics": metrics, "steps": trace})
                traces.append(trace)
            pairs.append({"plan": name, "seed": seed,
                          "first_separation": first_separation(*traces, threshold)})
    return {"seeds": seeds, "paths": paths, "headings_rad": headings, "dt": inbound.dt,
            "wheel_scales": [inbound.wheel_scale_left, inbound.wheel_scale_right],
            "particles": 800, "beams": 2, "beam_selection": "widest_pair", "likelihood_scale": 6.0,
            "separation_threshold_m": threshold, "runs": runs, "pairs": pairs}


def plot_study(data: dict, output: Path) -> None:
    import matplotlib.pyplot as plt

    seed = 4 if 4 in data["seeds"] else data["seeds"][0]
    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    for axis, (plan, path) in zip(axes, data["paths"].items()):
        axis.plot(*zip(*path), "k:", label="planned path")
        for run in data["runs"]:
            if run["seed"] != seed or run["plan"] != plan:
                continue
            steps = run["steps"]
            xy = [s["true_pose"][:2] for s in steps]
            label = f"{math.degrees(data['headings_rad'][run['heading_source']]):.1f}°"
            line, = axis.plot(*zip(*xy), label=f"{label}: {steps[-1]['stop_reason']}")
            axis.plot(*xy[-1], "x", color=line.get_color())
        axis.set(title=f"{plan}, seed {seed}", xlabel="x (m)", ylabel="y (m)", aspect="equal")
        axis.legend(fontsize="small")
    fig.tight_layout()
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    run_or_plot(__doc__, run_study, plot_study)
