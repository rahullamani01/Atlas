from dataclasses import replace
import json
from pathlib import Path

import pytest

from atlas.evaluation import get_scenario
from atlas.saved_run import load_run


def test_replan_dashboard_embeds_recorded_plan_change(monkeypatch, tmp_path):
    root = Path(__file__).resolve().parents[1]
    monkeypatch.syspath_prepend(str(root / "scripts"))
    from build_replay_dashboard import build_dashboard

    path = root / "experiments/runs/integrated-seed0.json"
    output = tmp_path / "replay.html"
    build_dashboard([path], output)
    html = output.read_text()
    payload = html.split('<script id="recordings" type="application/json">')[1].split("</script>")[0]
    run, = json.loads(payload)
    replan, = [e for e in run["events"] if e["kind"] == "replan"]
    replacement, = [s for s in run["samples"] if "new_plan" in s]
    assert replacement["time_s"] == replan["time_s"] == 4.05
    assert replacement["new_plan"] != run["plan"]
    assert replacement["added_obstacle"] not in run["world"]["obstacles"]


def test_saved_run_round_trip_and_corruption(monkeypatch, tmp_path):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "scripts"))
    from export_saved_runs import build_run, write_run

    data = build_run(replace(get_scenario("localization"), max_steps=4), 0, 0.0, "short")
    path = tmp_path / "runs" / "short.json"
    write_run(data, path)
    loaded = load_run(path)
    assert loaded["metrics"] == data["metrics"]
    assert len(loaded["samples"]) == 4
    assert loaded["events"][-1] == {"time_s": 0.2, "kind": "step_limit"}
    assert all(len(s["lidar_hits"]) == 2 for s in loaded["samples"])
    loaded["samples"][0]["lidar_hits"][0][1] = -1
    with pytest.raises(ValueError, match="LiDAR"):
        write_run(loaded, path)
    assert load_run(path)["id"] == "short"
    loaded["version"] = 999
    path.write_text(json.dumps(loaded))
    with pytest.raises(ValueError, match="version"):
        load_run(path)
