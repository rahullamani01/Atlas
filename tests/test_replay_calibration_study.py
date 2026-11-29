import importlib.util
from pathlib import Path
from types import SimpleNamespace

import pytest


spec = importlib.util.spec_from_file_location(
    "replay_calibration_study",
    Path(__file__).resolve().parents[1] / "scripts/replay_calibration_study.py",
)
study = importlib.util.module_from_spec(spec)
spec.loader.exec_module(study)


def test_paired_calibration_reuses_record_and_horizon(monkeypatch):
    records = {}
    calls = []

    def record(scenario, seed, particles, beams):
        assert seed not in records
        assert (scenario.wheel_scale_left, scenario.wheel_scale_right, particles, beams) == (0.99, 1.01, 800, 60)
        records[seed] = SimpleNamespace(seed=seed, duration=59, collisions=0, reached=True, true_goal_distance=0.07)
        return records[seed]

    def replay(scenario, drive, particles, beams, *, beam_selection, likelihood_scale, split_after_steps):
        assert drive is records[drive.seed]
        assert (particles, beams, beam_selection, likelihood_scale, split_after_steps) == (800, 2, "widest_pair", 6, 380)
        scales = (scenario.wheel_scale_left, scenario.wheel_scale_right)
        calls.append((drive.seed, scales))
        early, late = {(0.99, 1.01): (0.1, 0.8), (1, 1): (0.2, 0.3)}[scales]
        return SimpleNamespace(metrics={"prefix_rms": early, "remainder_rms": late})

    monkeypatch.setattr(study, "record_localization_drive", record)
    monkeypatch.setattr(study, "replay_localization", replay)
    data = study.run_study([2, 4])
    assert calls == [(seed, scales) for seed in (2, 4) for scales in ((0.99, 1.01), (1, 1))]
    for row in data["results"]:
        assert row["late_rms_change"] == pytest.approx(-0.5)
        assert row["late_rise_change"] == pytest.approx(-0.6)
