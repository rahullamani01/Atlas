from dataclasses import replace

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
