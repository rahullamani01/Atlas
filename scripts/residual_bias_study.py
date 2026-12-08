"""Phase 23: sweep opposing residual wheel biases in closed-loop navigation."""
from dataclasses import replace
from pathlib import Path

from closed_loop_calibration_study import run_calibration_conditions
from atlas.evaluation import get_scenario
from atlas.evaluation.study_cli import run_or_plot


def run_study(seeds: list[int], *, percentages=(0.0, 0.25, 0.50, 0.75, 1.0),
              scenario=None, reverse_plan=False) -> dict:
    if scenario is None:
        scenario = get_scenario("localization")
    conditions = []
    settings = {}
    for percent in percentages:
        label = f"{percent:.2f}%"
        left, right = 1 - percent / 100, 1 + percent / 100
        conditions.append((label, replace(scenario, wheel_scale_left=left, wheel_scale_right=right)))
        settings[label] = {"bias_percent": percent, "wheel_scale_left": left, "wheel_scale_right": right}
    data = run_calibration_conditions(seeds, scenario, conditions, reverse_plan=reverse_plan)
    data["settings"] = settings
    return data


def plot_study(data: dict, output: Path) -> None:
    import matplotlib.pyplot as plt

    fig, axis = plt.subplots(figsize=(7, 4))
    labels = sorted(data["settings"], key=lambda label: data["settings"][label]["bias_percent"])
    bias = [data["settings"][label]["bias_percent"] for label in labels]
    for key, title, marker in (("reported_arrivals", "Reported arrivals", "o"),
                               ("collision_free_true_finishes", "True finishes", "s"),
                               ("collisions", "Collisions", "x")):
        axis.plot(bias, [data["summary"][label][key] for label in labels], marker=marker, label=title)
    axis.set(xlabel="Opposing bias per wheel (%)", ylabel="Drives", xticks=bias,
             yticks=range(len(data["seeds"]) + 1))
    axis.legend()
    fig.tight_layout()
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    run_or_plot(__doc__, run_study, plot_study)
