"""Phase 29: test return-plan outcomes on original and reflected obstacle layouts."""
from dataclasses import asdict, replace
from pathlib import Path

from atlas.evaluation import get_scenario
from atlas.evaluation.scenarios import reflected_demo_world
from atlas.evaluation.study_cli import run_or_plot
from return_heading_study import compare_return_headings


def run_study(seeds: list[int]) -> dict:
    base = get_scenario("localization")
    maps = {}
    for name, factory in (("original", base.world), ("reflected", reflected_demo_world)):
        scenario = replace(base, world=factory)
        paths, cells = compare_return_headings(seeds, scenario, include_exact=True)
        maps[name] = {"world": asdict(factory()), "return_paths": paths, "cells": cells}
    return {"seeds": seeds, "wheel_scales": {"exact": [1.0, 1.0],
            "right high": [base.wheel_scale_left, base.wheel_scale_right]}, "maps": maps}


def plot_study(data: dict, output: Path) -> None:
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(2, 2, figsize=(10, 7), sharey=True)
    for column, (name, layout) in enumerate(data["maps"].items()):
        for row, condition in enumerate(("exact", "right high")):
            axis = axes[row, column]
            for plan in layout["return_paths"]:
                cells = [c for c in layout["cells"] if c["plan"] == plan]
                axis.plot([c["heading_source"] for c in cells],
                          [c["summary"][condition]["collision_free_true_finishes"] for c in cells],
                          "o-", label=plan)
            axis.set(title=f"{name} map, {condition}", xlabel="Starting heading taken from",
                     yticks=range(len(data["seeds"]) + 1))
    axes[0, 0].legend(title="Driven plan")
    for axis in axes[:, 0]:
        axis.set_ylabel("Collision-free true finishes")
    fig.tight_layout()
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    run_or_plot(__doc__, run_study, plot_study)
