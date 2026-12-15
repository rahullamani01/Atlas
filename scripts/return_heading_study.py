"""Phase 27: cross two return plans with their two native starting headings."""
from dataclasses import replace
import math
from pathlib import Path

from closed_loop_calibration_study import run_calibration_conditions
from atlas.evaluation import get_scenario
from atlas.evaluation.harness import _plan, _start_pose
from atlas.evaluation.study_cli import run_or_plot


def compare_return_headings(seeds, outbound, *, include_exact=False):
    inbound = replace(outbound, start=outbound.goal, goal=outbound.start)
    paths = {
        "replanned return": _plan(inbound)[-1],
        "reversed outbound": _plan(outbound)[-1][::-1],
    }
    conditions = [("right high", inbound)]
    if include_exact:
        conditions.append(("exact", replace(inbound, wheel_scale_left=1.0, wheel_scale_right=1.0)))
    cells = []
    for plan, reverse in (("replanned return", False), ("reversed outbound", True)):
        for source, path in paths.items():
            heading = _start_pose(path).theta
            data = run_calibration_conditions(
                seeds, inbound, conditions, reverse_plan=reverse, initial_heading=heading,
            )
            cells.append({"plan": plan, "heading_source": source, "heading_rad": heading, **data})
    return paths, cells


def run_study(seeds: list[int]) -> dict:
    _, cells = compare_return_headings(seeds, get_scenario("localization"))
    return {"seeds": seeds, "cells": cells}


def plot_study(data: dict, output: Path) -> None:
    import matplotlib.pyplot as plt

    fig, axis = plt.subplots(figsize=(8, 4))
    for key, title, marker in (("reported_arrivals", "Reported arrivals", "o"),
                               ("collision_free_true_finishes", "True finishes", "s"),
                               ("collisions", "Collisions", "x")):
        labels = [f"{c['plan']}\n{math.degrees(c['heading_rad']):.1f}°" for c in data["cells"]]
        axis.plot(labels, [c["summary"]["right high"][key] for c in data["cells"]], marker=marker, label=title)
    axis.set(ylabel="Drives", xlabel="Return plan and initial heading", yticks=range(len(data["seeds"]) + 1))
    axis.legend()
    fig.tight_layout()
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    run_or_plot(__doc__, run_study, plot_study)
