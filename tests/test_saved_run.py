from dataclasses import replace
import json
from pathlib import Path

import pytest

from atlas.evaluation import get_scenario
from atlas.saved_run import load_run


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
    loaded["version"] = 2
    path.write_text(json.dumps(loaded))
    with pytest.raises(ValueError, match="version"):
        load_run(path)
