"""Phase 25: compare wheel bias on outbound and return routes in the same world."""
from dataclasses import replace
from pathlib import Path

from residual_bias_study import run_study as run_bias_sweep
from atlas.evaluation import get_scenario
from atlas.evaluation.study_cli import run_or_plot


def run_study(seeds: list[int]) -> dict:
    outbound = get_scenario("localization")
    inbound = replace(outbound, start=outbound.goal, goal=outbound.start)
    routes = {}
    for direction, scenario in (("outbound", outbound), ("return", inbound)):
        routes[direction] = run_bias_sweep(seeds, percentages=(-1.0, 0.0, 1.0), scenario=scenario)
    return {"seeds": seeds, "routes": routes}


def plot_study(data: dict, output: Path) -> None:
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, 2, figsize=(9, 4), sharey=True)
    for axis, (direction, route) in zip(axes, data["routes"].items()):
        labels = sorted(route["settings"], key=lambda key: route["settings"][key]["bias_percent"])
        for metric, title, marker in (("reported_arrivals", "Reported arrivals", "o"),
                                      ("collision_free_true_finishes", "True finishes", "s"),
                                      ("collisions", "Collisions", "x")):
            axis.plot(labels, [route["summary"][key][metric] for key in labels], marker=marker, label=title)
        axis.set(title=direction.capitalize(), xlabel="Signed bias (negative = left high)",
                 yticks=range(len(data["seeds"]) + 1))
    axes[0].set_ylabel("Drives")
    axes[1].legend()
    fig.tight_layout()
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    run_or_plot(__doc__, run_study, plot_study)
