"""Phase 21: compare wheel calibrations on the same full-route replay."""
from dataclasses import asdict, replace
from pathlib import Path

from atlas.evaluation import get_scenario, record_localization_drive, replay_localization, summarize
from atlas.evaluation.study_cli import run_or_plot


def run_study(seeds: list[int]) -> dict:
    if not seeds or min(seeds) < 0 or len(set(seeds)) != len(seeds):
        raise ValueError("provide distinct, non-negative seeds")
    scenario = get_scenario("localization")
    calibrated = replace(scenario, wheel_scale_left=1.0, wheel_scale_right=1.0)
    split = round(19.0 / scenario.dt)
    results = []
    for seed in seeds:
        record = record_localization_drive(scenario, seed, 800, 60)
        scores = {}
        for label, condition in (("biased", scenario), ("calibrated", calibrated)):
            scores[label] = replay_localization(
                condition, record, 800, 2, beam_selection="widest_pair",
                likelihood_scale=6.0, split_after_steps=split,
            ).metrics
        late_change = scores["calibrated"]["remainder_rms"] - scores["biased"]["remainder_rms"]
        early_change = scores["calibrated"]["prefix_rms"] - scores["biased"]["prefix_rms"]
        results.append({
            "seed": seed, "duration": record.duration, "collisions": record.collisions,
            "reported_arrival": record.reached, "true_goal_distance": record.true_goal_distance,
            **scores,
            "late_rms_change": late_change,
            "late_rise_change": late_change - early_change,
        })
    config = asdict(scenario)
    config["world"] = f"{scenario.world.__module__}.{scenario.world.__qualname__}"
    return {
        "source_scenario": config, "particles": 800, "recording_beams": 60,
        "recording_selector": "scan_order", "recording_likelihood_scale": 0.2,
        "replay_beams": 2, "replay_selector": "widest_pair", "replay_likelihood_scale": 6.0,
        "calibrated_wheel_scales": [calibrated.wheel_scale_left, calibrated.wheel_scale_right],
        "prefix_steps": split, "prefix_seconds": split * scenario.dt, "results": results,
        "paired_summary": {
            key: summarize([r[key] for r in results]).as_dict()
            for key in ("late_rms_change", "late_rise_change")
        },
    }


def plot_study(data: dict, output: Path) -> None:
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, 2, figsize=(8, 4), sharey=True)
    for axis, key, title in zip(axes, ("prefix_rms", "remainder_rms"), ("First 19 s", "After 19 s")):
        for row in data["results"]:
            axis.plot(["Biased", "Calibrated"], [row["biased"][key], row["calibrated"][key]],
                      "o-", label=f"seed {row['seed']}")
        axis.set_title(title)
    axes[0].set_ylabel("Position RMS (m)")
    axes[1].legend()
    fig.tight_layout()
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    run_or_plot(__doc__, run_study, plot_study)
