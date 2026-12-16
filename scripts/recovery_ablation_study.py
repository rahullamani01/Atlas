"""Phase 30: toggle global relocalization after the same simulated pose jump."""
from dataclasses import asdict
from pathlib import Path

from atlas.control import PathFollower
from atlas.evaluation import get_scenario, simulate_relocalization, summarize
from atlas.evaluation.harness import RECOVERY_TOLERANCE
from atlas.evaluation.study_cli import run_or_plot


def run_study(seeds: list[int]) -> dict:
    if not seeds or min(seeds) < 0 or len(set(seeds)) != len(seeds):
        raise ValueError("provide distinct, non-negative seeds")
    scenario = get_scenario("relocalization")
    config = asdict(scenario)
    config["world"] = f"{scenario.world.__module__}.{scenario.world.__qualname__}"
    tolerance = PathFollower().goal_tolerance
    results, summary = [], {}
    for label, enabled in (("disabled", False), ("enabled", True)):
        group = []
        for seed in seeds:
            trace = simulate_relocalization(scenario, seed, 800, 60, recovery_enabled=enabled)
            m = trace.metrics
            # Score both arms from truth, independent of whether a reset occurred.
            reacquisition = next((i * scenario.dt for i, error in enumerate(
                trace.filter_errors[scenario.kidnap_step:]) if error < RECOVERY_TOLERANCE), None)
            row = {"seed": seed, "recovery": label, "metrics": m.as_dict(),
                   "events": [asdict(e) for e in trace.events if e.kind in
                              ("kidnap", "lost", "relocalized", "resumed")],
                   "first_within_tolerance_s": reacquisition,
                   "true_finish": m.collisions == 0 and m.final_error <= tolerance}
            group.append(row)
        results.extend(group)
        summary[label] = {
            "detections": sum(r["metrics"]["detection_latency"] >= 0 for r in group),
            "reacquisitions": sum(r["first_within_tolerance_s"] is not None for r in group),
            "reported_arrivals": sum(int(r["metrics"]["reached"]) for r in group),
            "true_finishes": sum(r["true_finish"] for r in group),
            "collisions": sum(r["metrics"]["collisions"] for r in group),
            "final_goal_distance_m": summarize([r["metrics"]["final_error"] for r in group]).as_dict(),
        }
    return {"scenario": config, "particles": 800, "beams": 60, "seeds": seeds,
            "reacquisition_tolerance_m": RECOVERY_TOLERANCE, "goal_tolerance_m": tolerance,
            "results": results, "summary": summary}


def plot_study(data: dict, output: Path) -> None:
    import matplotlib.pyplot as plt

    fig, axis = plt.subplots(figsize=(6, 4))
    for seed in data["seeds"]:
        rows = [r for r in data["results"] if r["seed"] == seed]
        axis.plot([r["recovery"] for r in rows], [r["metrics"]["final_error"] for r in rows],
                  "o-", label=f"seed {seed}")
    axis.axhline(data["goal_tolerance_m"], color="black", linestyle=":", label="Goal tolerance")
    axis.set(xlabel="Global relocalization", ylabel="Final true distance to goal (m)")
    axis.legend()
    fig.tight_layout()
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    run_or_plot(__doc__, run_study, plot_study)
