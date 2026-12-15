"""Named evaluation scenarios shared by tests, the benchmark and future work (Phase 7).

A scenario is a description, not a mutable run. `world` is a factory so every
run gets a fresh world and an obstacle injection can never leak between seeds.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Callable

from atlas.simulation.world import RectObstacle, World

KINDS = (
    "kinematics",
    "planning",
    "tracking",
    "localization",
    "recovery",
    "integrated",
    "relocalization",
    "slam",
    "slam_loop",
    "slam_online",
    "exploration",
)
CONTROLLERS = ("p", "pid")


def demo_world() -> World:
    """The 20 x 20 map used by the Phase 2-6 demos."""
    return World(20, 20, [
        RectObstacle(6, 0, 7, 14),     # vertical wall with a gap at the top
        RectObstacle(10, 9, 17, 10),   # horizontal wall
        RectObstacle(13, 2, 15, 4),    # free-standing block
    ])


def reflected_demo_world() -> World:
    """Same arena as demo_world, with obstacles reflected across y = height/2."""
    source = demo_world()
    return World(source.width, source.height, [
        RectObstacle(rect.xmin, source.height - rect.ymax, rect.xmax, source.height - rect.ymin)
        for rect in source.obstacles
    ])


def slam_world() -> World:
    """The true world for Phase 10: one extra block in the wall gap."""
    return World(20, 20, [
        RectObstacle(6, 0, 7, 14),     # vertical wall with a gap at the top
        RectObstacle(10, 9, 17, 10),   # horizontal wall
        RectObstacle(13, 2, 15, 4),    # free-standing block
        RectObstacle(6, 14, 7, 15),    # block the prior map does not know about
    ])


def slam_prior_world() -> World:
    """The map the robot starts with: missing block, one phantom obstacle."""
    return World(20, 20, [
        RectObstacle(6, 0, 7, 14),
        RectObstacle(10, 9, 17, 10),
        RectObstacle(13, 2, 15, 4),
        RectObstacle(1.0, 5.0, 2.2, 8.0),  # phantom: actually free space
    ])


def loop_world() -> World:
    """Phase 11 map: wall between start and goal, route loops around it."""
    return World(16, 16, [
        RectObstacle(7.8, 5.0, 8.2, 14.0),
    ])


def empty_world() -> World:
    """An unknown starting map: demo-world extent with no obstacles."""
    return World(20, 20, [])


@dataclass(frozen=True)
class Scenario:
    """One reproducible experiment configuration.

    ``kind`` selects the runner: kinematics, planning, tracking, localization,
    recovery, integrated, relocalization, slam, slam_loop, slam_online or
    exploration.
    ``controller`` and
    ``yaw_bias`` only affect tracking runs. ``inject_step`` / ``inject_rect``
    add a new obstacle after the given control step, which is how the recovery
    scenario changes the world mid-run. ``kidnap_step`` / ``kidnap_pose``
    teleport the robot for the relocalization scenario; odometry does not
    observe the move. ``prior_world`` supplies the map the robot starts with
    for mapping runs; it may omit real obstacles and contain phantom ones.
    ``goal_sequence`` lists extra goals visited after ``goal``; the online SLAM
    runner uses it to continue driving after a loop closure.
    ``coverage_target`` is the observed map fraction that ends an exploration
    run, so the robot stops on its own evidence rather than on a step budget.

    The sensor and odometry fields are experiment knobs. ``lidar_sigma`` is the
    range-noise standard deviation, and the wheel scales are the multiplicative
    odometry errors applied to each wheel. Defaults reproduce the numbers in
    the rest of the documentation. ``loop_closure`` disables loop detection in
    SLAM runs; ``map_repair`` freezes the live prior in mapping and SLAM runs.
    Offline reconstruction still builds maps for scoring. A frozen map has no
    observed cells, so its observed-surface repair metrics are not meaningful.
    """

    name: str
    kind: str
    world: Callable[[], World] = demo_world
    prior_world: Callable[[], World] | None = None
    start: tuple[float, float] = (1.125, 1.125)
    goal: tuple[float, float] = (18.125, 18.125)
    goal_sequence: tuple[tuple[float, float], ...] = ()
    resolution: float = 0.25
    inflation: float = 0.25
    dt: float = 0.05
    max_steps: int = 6000
    controller: str = "pid"
    yaw_bias: float = 0.0
    inject_step: int | None = None
    inject_rect: tuple[float, float, float, float] | None = None
    kidnap_step: int | None = None
    kidnap_pose: tuple[float, float, float] | None = None
    coverage_target: float = 0.95
    lidar_sigma: float = 0.02
    wheel_scale_left: float = 0.99
    wheel_scale_right: float = 1.01
    loop_closure: bool = True
    map_repair: bool = True

    def __post_init__(self) -> None:
        if not self.name:
            raise ValueError("name must be non-empty")
        if self.kind not in KINDS:
            raise ValueError(f"kind must be one of {KINDS}")
        if not self.loop_closure and self.kind not in ("slam_loop", "slam_online"):
            raise ValueError("loop_closure ablation requires a SLAM scenario")
        if not self.map_repair and self.kind not in ("slam", "slam_loop", "slam_online"):
            raise ValueError("map_repair ablation requires a mapping or SLAM scenario")
        if self.resolution <= 0:
            raise ValueError("resolution must be positive")
        if self.inflation < 0:
            raise ValueError("inflation must be non-negative")
        if self.dt <= 0:
            raise ValueError("dt must be positive")
        if self.max_steps < 1:
            raise ValueError("max_steps must be positive")
        if self.controller not in CONTROLLERS:
            raise ValueError(f"controller must be one of {CONTROLLERS}")
        for extra_goal in self.goal_sequence:
            if len(extra_goal) != 2:
                raise ValueError("goal_sequence entries must be (x, y)")
            if not all(math.isfinite(value) for value in extra_goal):
                raise ValueError("goal_sequence values must be finite")
        if self.prior_world is not None and not callable(self.prior_world):
            raise ValueError("prior_world must be callable")
        if (self.inject_step is None) != (self.inject_rect is None):
            raise ValueError(
                "inject_step and inject_rect must be provided together"
            )
        if self.inject_step is not None:
            if self.inject_step < 0:
                raise ValueError("inject_step must be non-negative")
            xmin, ymin, xmax, ymax = self.inject_rect
            if xmin >= xmax or ymin >= ymax:
                raise ValueError("inject_rect must have positive width and height")
        if (self.kidnap_step is None) != (self.kidnap_pose is None):
            raise ValueError(
                "kidnap_step and kidnap_pose must be provided together"
            )
        if self.kidnap_step is not None:
            if self.kidnap_step < 0:
                raise ValueError("kidnap_step must be non-negative")
            if len(self.kidnap_pose) != 3:
                raise ValueError("kidnap_pose must be (x, y, theta)")
            if not all(math.isfinite(value) for value in self.kidnap_pose):
                raise ValueError("kidnap_pose values must be finite")
        if not 0.0 < self.coverage_target <= 1.0:
            raise ValueError("coverage_target must be in (0, 1]")
        if not math.isfinite(self.lidar_sigma) or self.lidar_sigma < 0.0:
            raise ValueError("lidar_sigma must be finite and non-negative")
        if not math.isfinite(self.wheel_scale_left) or self.wheel_scale_left <= 0:
            raise ValueError("wheel_scale_left must be finite and positive")
        if not math.isfinite(self.wheel_scale_right) or self.wheel_scale_right <= 0:
            raise ValueError("wheel_scale_right must be finite and positive")


SCENARIOS: dict[str, Scenario] = {
    "kinematics": Scenario(
        name="kinematics",
        kind="kinematics",
        max_steps=126,
    ),
    "planning": Scenario(
        name="planning",
        kind="planning",
        inflation=0.20,
        max_steps=1,
    ),
    "tracking_pid": Scenario(
        name="tracking_pid",
        kind="tracking",
        controller="pid",
        yaw_bias=0.2,
    ),
    "tracking_p": Scenario(
        name="tracking_p",
        kind="tracking",
        controller="p",
        yaw_bias=0.2,
    ),
    "localization": Scenario(
        name="localization",
        kind="localization",
    ),
    "recovery": Scenario(
        name="recovery",
        kind="recovery",
        inflation=0.30,
        inject_step=80,
        inject_rect=(2.32, 5.7, 2.92, 6.3),
    ),
    "integrated": Scenario(
        name="integrated",
        kind="integrated",
        inflation=0.30,
        inject_step=80,
        inject_rect=(2.32, 5.7, 2.92, 6.3),
    ),
    "relocalization": Scenario(
        name="relocalization",
        kind="relocalization",
        inflation=0.30,
        kidnap_step=200,
        kidnap_pose=(2.125, 16.125, 0.0),
    ),
    "slam": Scenario(
        name="slam",
        kind="slam",
        world=slam_world,
        prior_world=slam_prior_world,
        inflation=0.30,
    ),
    "loop": Scenario(
        name="loop",
        kind="slam_loop",
        world=loop_world,
        prior_world=loop_world,
        start=(7.0, 9.5),
        goal=(9.0, 9.5),
        inflation=0.30,
        max_steps=1200,
    ),
    "online": Scenario(
        name="online",
        kind="slam_online",
        world=loop_world,
        prior_world=loop_world,
        start=(7.0, 9.5),
        goal=(9.0, 9.5),
        goal_sequence=((10.0, 9.5),),
        inflation=0.30,
        max_steps=1600,
    ),
    "explore": Scenario(
        name="explore",
        kind="exploration",
        world=demo_world,
        prior_world=empty_world,
        inflation=0.30,
        max_steps=2600,
        coverage_target=0.95,
    ),
}


def get_scenario(name: str) -> Scenario:
    """Return a named scenario or raise a clear ``KeyError``."""
    try:
        return SCENARIOS[name]
    except KeyError as error:
        raise KeyError(f"unknown scenario: {name!r}") from error


def default_scenarios() -> list[Scenario]:
    """The full suite, in the order the benchmark prints it."""
    return list(SCENARIOS.values())
