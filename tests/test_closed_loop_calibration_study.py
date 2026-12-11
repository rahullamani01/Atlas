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
                               likelihood_scale=6.0, include_drive_metrics=True, reverse_plan=False,
                               initial_heading=None)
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


def test_residual_bias_conditions_pair_the_same_seeds(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "scripts"))
    import residual_bias_study
    import closed_loop_calibration_study

    calls = []

    def drive(condition, seed, **options):
        calls.append((condition.wheel_scale_left, condition.wheel_scale_right, seed))
        return SimpleNamespace(metrics=dict(reached=True, collisions=0, true_goal_distance=0.05,
                                            filter_rms=0.1, duration=1))

    monkeypatch.setattr(closed_loop_calibration_study, "run_localization", drive)
    data = residual_bias_study.run_study([3, 1])
    assert calls == [(1 - bias, 1 + bias, seed) for bias in (0, 0.0025, 0.005, 0.0075, 0.01)
                     for seed in (3, 1)]
    assert list(data["settings"]) == ["0.00%", "0.25%", "0.50%", "0.75%", "1.00%"]
    assert all(group["collision_free_true_finishes"] == 2 for group in data["summary"].values())


def test_bias_direction_pairs_wheel_sign_within_seed(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "scripts"))
    import bias_direction_study
    import closed_loop_calibration_study

    def drive(condition, seed, **options):
        left_high = condition.wheel_scale_left > condition.wheel_scale_right
        distance = 0.05 if left_high == (seed == 3) else 0.2
        return SimpleNamespace(metrics=dict(reached=True, collisions=0, true_goal_distance=distance,
                                            filter_rms=0.1, duration=1))

    monkeypatch.setattr(closed_loop_calibration_study, "run_localization", drive)
    data = bias_direction_study.run_study([3, 1])
    assert len(data["results"]) == 18
    assert data["paired_finishes"] == [
        {"magnitude_percent": magnitude, "seed": seed,
         "left_high_true_finish": seed == 3, "right_high_true_finish": seed == 1}
        for magnitude in (0.25, 0.5, 0.75, 1.0) for seed in (3, 1)
    ]


def test_return_trip_changes_only_endpoints_between_sweeps(monkeypatch):
    from dataclasses import replace

    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "scripts"))
    import return_route_study

    scenario = return_route_study.get_scenario("localization")
    calls = []

    def sweep(seeds, *, percentages, scenario):
        calls.append((seeds, percentages, scenario))
        return scenario.start

    monkeypatch.setattr(return_route_study, "run_bias_sweep", sweep)
    data = return_route_study.run_study([3, 0])
    assert data["routes"] == {"outbound": scenario.start, "return": scenario.goal}
    assert calls == [
        ([3, 0], (-1.0, 0.0, 1.0), route) for route in
        (scenario, replace(scenario, start=scenario.goal, goal=scenario.start))
    ]
