"""Phase 20: separate early and later localization error on recorded drives."""
from dataclasses import asdict
from pathlib import Path

from atlas.evaluation import get_scenario, record_localization_drive, replay_localization, summarize
from atlas.evaluation.study_cli import run_or_plot


def run_study(seeds: list[int]) -> dict:
    if not seeds or min(seeds) < 0 or len(set(seeds)) != len(seeds):
        raise ValueError("provide distinct, non-negative seeds")
    scenario = get_scenario("localization")
    split_steps = round(19.0 / scenario.dt)
    results = []
    for seed in seeds:
        drives = {}
        for label, beams in (("two_return_source", 2), ("sixty_return_source", 60)):
            record = record_localization_drive(scenario, seed, 800, beams)
            metrics = replay_localization(
                scenario, record, 800, 2, beam_selection="widest_pair",
                likelihood_scale=6.0, split_after_steps=split_steps,
            ).metrics
            drives[label] = {
                "recording_beams": beams, "collisions": record.collisions,
                "reported_arrival": record.reached, "duration": record.duration,
                "true_goal_distance": record.true_goal_distance, **metrics,
            }
        full_route = drives["sixty_return_source"]
        results.append({
            "seed": seed, **drives,
            "prefix_delta_60_minus_2": full_route["prefix_rms"] - drives["two_return_source"]["prefix_rms"],
            "later_minus_early_60": full_route["remainder_rms"] - full_route["prefix_rms"],
        })
    config = asdict(scenario)
    config["world"] = f"{scenario.world.__module__}.{scenario.world.__qualname__}"
    return {
        "scenario": config, "particles": 800, "recording_selector": "scan_order",
        "recording_scale": 0.2, "replay_selector": "widest_pair", "replay_scale": 6.0,
        "replay_beams": 2, "prefix_steps": split_steps, "prefix_seconds": split_steps * scenario.dt,
        "results": results,
        "summary": {
            key: summarize([row[key] for row in results]).as_dict()
            for key in ("prefix_delta_60_minus_2", "later_minus_early_60")
        },
    }


def plot_study(data: dict, output: Path) -> None:
    import matplotlib.pyplot as plt

    fig, axis = plt.subplots(figsize=(7, 4))
    for row in data["results"]:
        full_route = row["sixty_return_source"]
        axis.plot(["2-return source\nearly", "60-return source\nearly", "60-return source\nlater"],
                  [row["two_return_source"]["prefix_rms"], full_route["prefix_rms"],
                   full_route["remainder_rms"]], "o-", label=f"seed {row['seed']}")
    axis.set(ylabel="Widest-pair position RMS (m)", title=f"Split at {data['prefix_seconds']:g} s")
    axis.legend()
    fig.tight_layout()
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    run_or_plot(__doc__, run_study, plot_study)
