"""Phase 26: compare two planned paths for the same return journey."""
from dataclasses import replace

from residual_bias_study import run_study as run_bias_sweep
from return_route_study import plot_study
from atlas.evaluation import get_scenario
from atlas.evaluation.study_cli import run_or_plot


def run_study(seeds: list[int]) -> dict:
    outbound = get_scenario("localization")
    inbound = replace(outbound, start=outbound.goal, goal=outbound.start)
    routes = {}
    for label, reverse in (("replanned return", False), ("reversed outbound", True)):
        routes[label] = run_bias_sweep(
            seeds, scenario=inbound, percentages=(-1.0, 0.0, 1.0), reverse_plan=reverse,
        )
        routes[label]["reverse_plan"] = reverse
    return {"seeds": seeds, "routes": routes}


if __name__ == "__main__":
    run_or_plot(__doc__, run_study, plot_study)
