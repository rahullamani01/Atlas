from dataclasses import replace

import pytest

from atlas.evaluation import get_scenario, harness


def test_reverse_search_follows_outbound_waypoints_in_reverse(monkeypatch):
    outbound = get_scenario("localization")
    inbound = replace(outbound, start=outbound.goal, goal=outbound.start, max_steps=1)
    expected = harness._plan(outbound)[-1][::-1]
    assert expected != harness._plan(inbound)[-1]
    observed = []
    compute = harness.PathFollower.compute

    def capture(self, pose, path, dt):
        observed.append(path.copy())
        return compute(self, pose, path, dt)

    monkeypatch.setattr(harness.PathFollower, "compute", capture)
    harness.run_localization(inbound, reverse_plan=True)
    assert observed == [expected]
    assert expected[0] == inbound.start and expected[-1] == inbound.goal


def test_heading_override_preserves_start_position(monkeypatch):
    scenario = replace(get_scenario("localization"), max_steps=1)
    initialize = harness.ParticleFilter.initialize
    starts = []

    def capture(self, pose, **kwargs):
        starts.append((pose.x, pose.y, pose.theta))
        return initialize(self, pose, **kwargs)

    monkeypatch.setattr(harness.ParticleFilter, "initialize", capture)
    harness.run_localization(scenario, initial_heading=1.25)
    assert starts == [(*scenario.start, 1.25)]
    with pytest.raises(ValueError, match="finite"):
        harness.run_localization(scenario, initial_heading=float("nan"))


def test_trace_preserves_metrics_and_records_terminal_sample():
    scenario = replace(get_scenario("localization"), max_steps=3)
    trace = []
    result = harness.run_localization(scenario, trace=trace)
    assert result.metrics == harness.run_localization(scenario).metrics
    assert [row["time_s"] for row in trace] == [i * scenario.dt for i in range(1, 4)]
    assert [row["stop_reason"] for row in trace] == [None, None, "step_limit"]
    assert all(row["clearance_m"] >= 0 for row in trace)


def test_clearance_includes_body_radius_walls_and_obstacle_corners():
    from atlas.simulation.world import RectObstacle, World

    world = World(20, 20, [RectObstacle(7, 7, 8, 8)])
    assert world.body_clearance(1, 2, 0.25) == 0.75
    assert world.body_clearance(11, 12, 0.25) == 4.75
