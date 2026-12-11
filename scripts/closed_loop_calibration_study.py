"""Phase 22: let the two-return filter steer with biased or calibrated wheels."""
from dataclasses import asdict, replace
from pathlib import Path

from atlas.control import PathFollower
from atlas.evaluation import get_scenario, run_localization, summarize
from atlas.evaluation.study_cli import run_or_plot


def is_true_finish(metrics, tolerance):
    return metrics["collisions"] == 0 and metrics["true_goal_distance"] <= tolerance


def run_calibration_conditions(seeds, scenario, conditions, *, reverse_plan=False, initial_heading=None):
    """Drive each labeled wheel-scale condition and score true finishes identically."""
    if not seeds or min(seeds) < 0 or len(set(seeds)) != len(seeds):
        raise ValueError("provide distinct, non-negative seeds")
    tolerance = PathFollower().goal_tolerance
    results, summary = [], {}
    for label, condition in conditions:
        drives = []
        for seed in seeds:
            metrics = run_localization(
                condition, seed, particles=800, beams=2, beam_selection="widest_pair",
                likelihood_scale=6.0, include_drive_metrics=True, reverse_plan=reverse_plan,
                initial_heading=initial_heading,
            ).metrics
            drives.append(metrics)
            results.append({"seed": seed, "calibration": label, "metrics": metrics})
        summary[label] = {
            "reported_arrivals": sum(int(m["reached"]) for m in drives),
            "collision_free_true_finishes": sum(
                is_true_finish(m, tolerance) for m in drives
            ),
            "collisions": sum(m["collisions"] for m in drives),
            **{key: summarize([m[key] for m in drives]).as_dict()
               for key in ("filter_rms", "duration", "true_goal_distance")},
        }
    config = asdict(scenario)
    config["world"] = f"{scenario.world.__module__}.{scenario.world.__qualname__}"
    return {
        "scenario": config,
        "particles": 800, "beams": 2, "beam_selection": "widest_pair",
        "likelihood_scale": 6.0, "goal_tolerance": tolerance, "seeds": seeds,
        "results": results, "summary": summary,
    }


def run_study(seeds: list[int]) -> dict:
    scenario = get_scenario("localization")
    calibrated = replace(scenario, wheel_scale_left=1.0, wheel_scale_right=1.0)
    data = run_calibration_conditions(seeds, scenario, (("biased", scenario), ("calibrated", calibrated)))
    data["calibrated_wheel_scales"] = [1.0, 1.0]
    return data


def plot_study(data: dict, output: Path) -> None:
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, 2, figsize=(9, 4))
    for axis, key, label in zip(axes, ("true_goal_distance", "filter_rms"),
                                ("Final true distance to goal (m)", "Position RMS (m)")):
        for seed in data["seeds"]:
            rows = [row for row in data["results"] if row["seed"] == seed]
            axis.plot([row["calibration"] for row in rows], [row["metrics"][key] for row in rows],
                      "o-", label=f"seed {seed}")
        axis.set_ylabel(label)
    axes[0].axhline(data["goal_tolerance"], linestyle=":", color="black", label="Goal tolerance")
    axes[0].legend()
    fig.tight_layout()
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    run_or_plot(__doc__, run_study, plot_study)
