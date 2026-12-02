"""Phase 24: swap the high-reading wheel at each residual bias magnitude."""
from closed_loop_calibration_study import is_true_finish
from residual_bias_study import plot_study, run_study as run_bias_sweep
from atlas.evaluation.study_cli import run_or_plot


def run_study(seeds: list[int]) -> dict:
    magnitudes = (0.25, 0.50, 0.75, 1.0)
    percentages = sorted([0.0, *magnitudes, *(-value for value in magnitudes)])
    data = run_bias_sweep(seeds, percentages=percentages)
    finishes = {}
    for row in data["results"]:
        metrics = row["metrics"]
        percent = data["settings"][row["calibration"]]["bias_percent"]
        finishes[percent, row["seed"]] = is_true_finish(metrics, data["goal_tolerance"])
    pairs = []
    for magnitude in magnitudes:
        for seed in seeds:
            pairs.append({
                "magnitude_percent": magnitude, "seed": seed,
                "left_high_true_finish": finishes[-magnitude, seed],
                "right_high_true_finish": finishes[magnitude, seed],
            })
    data["paired_finishes"] = pairs
    return data


if __name__ == "__main__":
    run_or_plot(__doc__, run_study, plot_study)
