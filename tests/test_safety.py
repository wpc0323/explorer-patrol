import math

import pytest

from patrol.gridmap import make_demo_map
from patrol.robot import QuadrupedSim
from patrol.safety import QuadrupedSafetyGuard


@pytest.fixture(scope="module")
def guarded():
    robot = QuadrupedSim()
    omap = make_demo_map()
    guard = QuadrupedSafetyGuard(robot, omap)
    return robot, omap, guard


def test_safe_command_is_accepted_without_event(guarded):
    robot, omap, guard = guarded
    robot.reset(0.0, 0.0, 0.0)
    robot.settle(0.6)
    before = guard.events
    cmd = guard.approve(0.47, 0.0, 0.0)   # nominal cruise command in open space
    assert cmd == pytest.approx((0.47, 0.0, 0.0), abs=1e-6)
    assert guard.events == before


def test_guard_stops_when_inside_unsafe_clearance(guarded):
    robot, omap, guard = guarded
    # stand sideways 0.22 m from the east wall inner surface (x = 3.8): inside the
    # guard's min clearance (0.26) -> every candidate must be rejected -> zero cmd
    robot.reset(3.58, 0.0, math.pi / 2)
    robot.settle(0.4)
    assert omap.clearance_at(*robot.pose()[:2]) < guard.min_clearance
    before = guard.events
    vx, vy, wz = guard.approve(0.62, 0.0, 0.0)
    assert guard.events == before + 1
    assert (vx, vy, wz) == pytest.approx((0.0, 0.0, 0.0), abs=1e-9)
    # a second consecutive rejected tick belongs to the same episode
    guard.approve(0.62, 0.0, 0.0)
    assert guard.events == before + 1
    # once a command is accepted again, a later intervention is a new episode
    robot.reset(0.0, 0.0, 0.0)
    robot.settle(0.6)
    assert guard.approve(0.47, 0.0, 0.0) == pytest.approx((0.47, 0.0, 0.0), abs=1e-6)
    robot.reset(3.55, 0.0, math.pi / 2)
    robot.settle(0.4)
    guard.approve(0.62, 0.0, 0.0)
    assert guard.events == before + 2


def test_zero_command_is_safe_in_open_space(guarded):
    robot, omap, guard = guarded
    robot.reset(0.0, 0.0, 0.0)
    robot.settle(0.6)
    before = guard.events
    assert guard.approve(0.0, 0.0, 0.0) == pytest.approx((0.0, 0.0, 0.0), abs=1e-9)
    assert guard.events == before


def test_candidates_ladder_is_deduplicated():
    robot = QuadrupedSim()
    guard = QuadrupedSafetyGuard(robot, make_demo_map())
    cands = guard.candidates(0.47, 0.0, 0.6)
    assert len({tuple(round(v, 6) for v in c) for c in cands}) == len(cands)
    assert cands[0] == pytest.approx((0.47, 0.0, 0.6), abs=1e-6)
    assert cands[-1] == pytest.approx((0.0, 0.0, 0.0), abs=1e-9)
    # a tiny translation below the policy dead-zone collapses to pure rotation
    tiny = guard.candidates(0.1, 0.0, 0.6)
    assert tiny[0] == pytest.approx((0.0, 0.0, 0.6), abs=1e-6)
