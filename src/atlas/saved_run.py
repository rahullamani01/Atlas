"""Read and inspect a saved Atlas run using only the standard library."""
import argparse
import json
import math
from pathlib import Path


def _vector(value, size):
    return isinstance(value, list) and len(value) == size and all(math.isfinite(x) for x in value)


def load_run(path: Path) -> dict:
    """Load a saved run and check its version, timeline and terminal metrics."""
    data = json.loads(path.read_text(encoding="utf-8"))
    if (not isinstance(data, dict) or data.get("format") != "atlas.saved_run"
            or type(data.get("version")) is not int or data["version"] not in (1, 2)):
        raise ValueError("expected atlas.saved_run version 1 or 2")
    try:
        samples = data["samples"]
        dt = data["config"]["dt_s"]
        metrics = data["metrics"]
        world, plan = data["world"], data["plan"]
        if (not data["id"] or data["units"] != {"distance": "m", "angle": "rad", "time": "s"}
                or not _vector(data["initial_true_pose"], 3) or not plan
                or not all(_vector(p, 2) for p in plan)
                or (data["version"] == 1 and data["initial_true_pose"][:2] != plan[0])):
            raise ValueError("invalid run header or plan")
        if (not all(math.isfinite(world[k]) and world[k] > 0 for k in ("width", "height"))
                or not isinstance(world["obstacles"], list)):
            raise ValueError("invalid map")
        for rect in world["obstacles"]:
            if not (0 <= rect["xmin"] < rect["xmax"] <= world["width"]
                    and 0 <= rect["ymin"] < rect["ymax"] <= world["height"]):
                raise ValueError("invalid map rectangle")
        events = data["events"]
        if ((data["version"] == 1 and len(events) != 2)
                or len(events) < 2 or events[0] != {"time_s": 0, "kind": "start"}):
            raise ValueError("expected start and terminal events")
        if any(not (a["time_s"] <= b["time_s"] and isinstance(b["kind"], str))
               for a, b in zip(events, events[1:])):
            raise ValueError("invalid event timeline")
        if not samples or not math.isfinite(dt) or dt <= 0:
            raise ValueError("expected a nonempty timeline and positive time step")
        for step, sample in enumerate(samples, 1):
            if not math.isclose(sample["time_s"], step * dt):
                raise ValueError(f"invalid time at step {step}")
            index = sample["waypoint_index"]
            if data["version"] == 2:
                if not _vector(sample["scan_pose"], 3):
                    raise ValueError("version 2 requires a pre-motion scan pose")
                if "new_plan" in sample:
                    updated = sample["new_plan"]
                    if not updated or not all(_vector(p, 2) for p in updated) or updated[-1] != plan[-1]:
                        raise ValueError("invalid replacement plan")
                    plan = updated
                if "added_obstacle" in sample:
                    rect = sample["added_obstacle"]
                    if not (0 <= rect["xmin"] < rect["xmax"] <= world["width"]
                            and 0 <= rect["ymin"] < rect["ymax"] <= world["height"]):
                        raise ValueError("invalid added obstacle")
            if (not _vector(sample["true_pose"], 3) or not _vector(sample["estimated_pose"], 3)
                    or not _vector(sample["command_vw"], 2) or not math.isfinite(sample["clearance_m"])
                    or type(index) is not int or not 0 <= index < len(plan) or sample["waypoint_xy"] != plan[index]):
                raise ValueError(f"invalid state at step {step}")
            hits = sample["lidar_hits"]
            if (not isinstance(hits, list) or len(hits) > data["config"]["beams"]
                    or not all(_vector(hit, 2) and hit[1] >= 0 for hit in hits)):
                raise ValueError(f"invalid LiDAR hits at step {step}")
        final = samples[-1]
        event = data["events"][-1]
        terminals = ("reported_arrival", "collision", "step_limit")
        if data["version"] == 2:
            terminals += ("failed",)
        if (event["kind"] not in terminals
                or event["time_s"] != final["time_s"] or metrics["duration"] != final["time_s"]):
            raise ValueError("terminal event and duration must match the final sample")
        if bool(metrics["reached"]) != (event["kind"] == "reported_arrival") or (
            bool(metrics["collisions"]) != (event["kind"] == "collision")
        ):
            raise ValueError("terminal event disagrees with benchmark outcome")
        distance = math.dist(final["true_pose"][:2], data["plan"][-1])
        if not math.isclose(distance, metrics["true_goal_distance"], abs_tol=1e-12):
            raise ValueError("final true pose disagrees with goal distance")
    except (KeyError, TypeError, IndexError) as exc:
        raise ValueError(f"incomplete saved run: {exc}") from exc
    return data


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("path", type=Path)
    run = load_run(parser.parse_args().path)
    print(json.dumps({"id": run["id"], "samples": len(run["samples"]),
                      "stop": run["events"][-1], "metrics": run["metrics"]}, indent=2))
