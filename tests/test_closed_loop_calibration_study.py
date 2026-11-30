import importlib.util
from pathlib import Path
from types import SimpleNamespace


spec = importlib.util.spec_from_file_location(
    "closed_loop_calibration_study",
    Path(__file__).resolve().parents[1] / "scripts/closed_loop_calibration_study.py",
)
study = importlib.util.module_from_spec(spec)
spec.loader.exec_module(study)


def test_true_finish_requires_clearance_and_true_distance(monkeypatch):
    calls = []

    def drive(condition, seed, **options):
        calls.append((condition.wheel_scale_left, condition.wheel_scale_right, seed))
        assert options == dict(particles=800, beams=2, beam_selection="widest_pair",
                               likelihood_scale=6.0, include_drive_metrics=True)
        reached, collisions, distance = [(1, 0, 0.101), (0, 1, 0.09), (0, 0, 0.1), (1, 0, 0.23)][seed]
        return SimpleNamespace(metrics=dict(reached=reached, collisions=collisions,
                                            true_goal_distance=distance, filter_rms=0.2, duration=1))

    monkeypatch.setattr(study, "run_localization", drive)
    data = study.run_study([0, 1, 2, 3])
    assert calls == [(l, r, seed) for l, r in ((0.99, 1.01), (1, 1)) for seed in range(4)]
    for group in data["summary"].values():
        assert group["reported_arrivals"] == 2
        assert group["collision_free_true_finishes"] == 1
        assert group["collisions"] == 1
