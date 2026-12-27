import math

import pytest

from patrol.config import ARRIVE_RADIUS, ROBOT_RADIUS
from patrol.navigator import Navigator, wrap_angle
from patrol.perception import DepthCameraPerception
from patrol.robot import QuadrupedSim


class FakeRobot:
    def __init__(self, x=0.0, y=0.0, yaw=0.0):
        self._pose = (x, y, yaw)
        self.sim_time = 0.0
        self.cmd = (0.0, 0.0, 0.0)
        self.stopped = True

    def pose(self):
        return self._pose

    def set_command(self, vx, vy, yaw_rate=0.0):
        self.cmd = (vx, vy, yaw_rate)
        self.stopped = False

    def stop(self):
        self.cmd = (0.0, 0.0, 0.0)
        self.stopped = True


def test_wrap_angle():
    assert abs(wrap_angle(3 * math.pi)) == pytest.approx(math.pi)
    assert abs(wrap_angle(-3 * math.pi)) == pytest.approx(math.pi)
    assert wrap_angle(0.1) == pytest.approx(0.1)


def test_goto_point_plans_and_drives(omap):
    nav = Navigator(omap)
    robot = FakeRobot(0.0, 0.0, 0.0)
    nav.request_goto_point(2.0, 0.0)
    nav.update(robot, [], 0.02)
    snap = nav.snapshot()
    assert snap["status"] == "running"
    assert snap["target"]["x"] == pytest.approx(2.0, abs=0.06)
    assert len(snap["path"]) >= 2
    assert robot.stopped is False and robot.cmd[0] > 0.0


def test_reject_goto_when_disabled(omap):
    from patrol.waypoints import Waypoint

    nav = Navigator(omap, goto_enabled=False)
    robot = FakeRobot(0.0, 0.0, 0.0)
    nav.request_goto_point(2.0, 0.0)
    snap = nav.snapshot()
    assert snap["status"] == "failed" and "禁用" in snap["message"]
    assert snap["last_result"]["ok"] is False
    nav.update(robot, [], 0.02)
    assert robot.cmd == (0.0, 0.0, 0.0)
    nav.request_goto_waypoint(Waypoint("W1", "北侧通道", 2.6, 2.8))
    assert "禁用" in nav.snapshot()["message"]


def test_real_units_commands_are_physical(omap):
    nav = Navigator(omap, real_units=True, speed=0.15)
    robot = FakeRobot(0.0, 0.0, 0.0)
    nav.request_goto_point(2.0, 0.0)
    nav.update(robot, [], 0.02)
    assert robot.cmd[0] == pytest.approx(0.15, abs=0.02)   # m/s directly
    assert robot.cmd[1] == 0.0

    nav = Navigator(omap, real_units=True, speed=0.15, turn_cmd=0.4)
    robot = FakeRobot(0.0, 0.0, 0.0)
    nav.request_goto_point(0.0, -2.0)   # straight south -> 90 deg heading error -> rotate in place
    nav.update(robot, [], 0.02)
    assert robot.cmd[0] == 0.0
    assert abs(robot.cmd[2]) == pytest.approx(0.4, abs=1e-6)


def test_mission_queue_visits_in_order_then_stops(omap):
    from patrol.waypoints import Waypoint

    nav = Navigator(omap)
    robot = FakeRobot(0.0, 0.0, 0.0)
    wps = [Waypoint("A", "A点", 1.0, 0.0), Waypoint("B", "B点", 1.0, 1.0)]
    nav.request_mission(wps, loop=False)
    nav.update(robot, [], 0.02)
    snap = nav.snapshot()
    assert snap["status"] == "running" and snap["target"]["name"] == "A"
    assert snap["mission"]["total"] == 2 and snap["mission"]["index"] == 0
    assert snap["mission"]["loop"] is False and snap["mission"]["active"] is True

    # arrive at A -> mission automatically moves on to B
    tx, ty = snap["target"]["x"], snap["target"]["y"]
    robot._pose = (tx, ty, 0.0)
    robot.sim_time = 10.0
    nav.update(robot, [], 0.02)
    snap = nav.snapshot()
    assert snap["status"] == "running" and snap["target"]["name"] == "B"
    assert snap["mission"]["index"] == 1 and snap["mission"]["completed_legs"] == 1
    nav.update(robot, [], 0.02)   # next tick drives toward B
    assert robot.stopped is False

    # arrive at B -> mission completes and robot stays stopped
    tx, ty = snap["target"]["x"], snap["target"]["y"]
    robot._pose = (tx, ty, 0.0)
    robot.sim_time = 20.0
    nav.update(robot, [], 0.02)
    snap = nav.snapshot()
    assert snap["status"] == "arrived"
    assert snap["last_result"]["ok"] is True
    assert snap["last_result"]["n_targets"] == 2 and snap["last_result"]["completed_legs"] == 2
    assert snap["mission"]["active"] is False
    assert robot.stopped is True


def test_mission_loop_cycles_until_stopped(omap):
    from patrol.waypoints import Waypoint

    nav = Navigator(omap)
    robot = FakeRobot(0.0, 0.0, 0.0)
    wps = [Waypoint("A", "A点", 1.0, 0.0), Waypoint("B", "B点", 1.0, 1.0)]
    nav.request_mission(wps, loop=True)
    nav.update(robot, [], 0.02)
    for sim_t in (5.0, 9.0):
        snap = nav.snapshot()
        tx, ty = snap["target"]["x"], snap["target"]["y"]
        robot._pose = (tx, ty, 0.0)
        robot.sim_time = sim_t
        nav.update(robot, [], 0.02)
    snap = nav.snapshot()
    assert snap["status"] == "running" and snap["target"]["name"] == "A"
    assert snap["mission"]["cycles"] == 1 and snap["mission"]["index"] == 0
    assert snap["mission"]["completed_legs"] == 2 and snap["mission"]["loop"] is True

    # stop breaks the loop and clears the mission
    nav.request_stop()
    nav.update(robot, [], 0.02)
    snap = nav.snapshot()
    assert snap["status"] == "stopped" and snap["mission"] is None and robot.stopped is True


def test_mission_rejected_when_goto_disabled(omap):
    from patrol.waypoints import Waypoint

    nav = Navigator(omap, goto_enabled=False)
    nav.request_mission([Waypoint("A", "A点", 1.0, 0.0)], loop=True)
    snap = nav.snapshot()
    assert snap["status"] == "failed" and "禁用" in snap["message"] and snap["mission"] is None


def test_obstacle_makes_robot_wait_then_resume(omap):
    nav = Navigator(omap)
    robot = FakeRobot(0.0, 0.0, 0.0)
    nav.request_goto_point(2.0, 0.0)
    nav.update(robot, [], 0.02)
    assert nav.snapshot()["status"] == "running"
    nav.update(robot, [{"id": 1, "x": 0.5, "y": 0.0, "age": 0.0}], 0.02)
    snap = nav.snapshot()
    assert snap["status"] == "avoiding"
    assert robot.stopped is True and robot.cmd == (0.0, 0.0, 0.0)
    nav.update(robot, [], 0.02)
    snap = nav.snapshot()
    assert snap["status"] == "running" and robot.stopped is False


def test_dynamic_obstacle_triggers_detour(omap):
    from patrol.navigator import _dist_point_polyline

    nav = Navigator(omap)
    robot = FakeRobot(0.0, 0.0, 0.0)
    nav.request_goto_point(2.5, 0.0)
    nav.update(robot, [], 0.02)
    assert nav.snapshot()["status"] == "running"
    assert nav.snapshot()["detour"] is False

    # obstacle on the straight path 1.2 m ahead: outside hard-stop radius -> detour
    obs = [{"id": 1, "x": 1.2, "y": 0.0, "age": 0.0}]
    nav.update(robot, obs, 0.02)
    snap = nav.snapshot()
    assert snap["status"] == "avoiding" and snap["detour"] is True
    path = [tuple(p) for p in snap["path"]]
    assert len(path) >= 3
    segs = [[path[i], path[i + 1]] for i in range(len(path) - 1)]
    min_d = min(_dist_point_polyline(1.2, 0.0, seg) for seg in segs)
    assert min_d > 0.70
    assert robot.stopped is False  # keeps moving along the detour

    # obstacle disappears -> back to the direct route
    nav.update(robot, [], 0.02)
    snap = nav.snapshot()
    assert snap["status"] == "running" and snap["detour"] is False
    assert len(snap["path"]) == 2


def test_stop_and_unreachable_target(omap):
    nav = Navigator(omap)
    robot = FakeRobot(0.0, 0.0, 0.0)
    # unreachable target (centre of the pillar)
    nav.request_goto_point(1.9, 0.8)
    nav.update(robot, [], 0.02)
    snap = nav.snapshot()
    assert snap["status"] == "failed" and "不可通行" in snap["message"]
    # start a valid mission then stop
    nav.request_goto_point(2.0, 0.0)
    nav.update(robot, [], 0.02)
    assert nav.snapshot()["status"] == "running"
    nav.request_stop()
    nav.update(robot, [], 0.02)
    snap = nav.snapshot()
    assert snap["status"] == "stopped" and robot.stopped is True


def test_arrival(omap):
    nav = Navigator(omap)
    robot = FakeRobot(0.0, 0.0, 0.0)
    nav.request_goto_point(2.0, 0.0)
    nav.update(robot, [], 0.02)
    nav.update(robot, [], 0.02)  # make sure planning completed
    tx, ty = nav.snapshot()["target"]["x"], nav.snapshot()["target"]["y"]
    robot._pose = (tx + 0.05, ty, 0.0)
    robot.sim_time = 12.0
    nav.update(robot, [], 0.02)
    snap = nav.snapshot()
    assert snap["status"] == "arrived"
    assert snap["last_result"]["ok"] is True
    assert snap["last_result"]["final_error_m"] < ARRIVE_RADIUS
    assert robot.stopped is True


@pytest.fixture(scope="module")
def sim_env(omap, robot):
    per = DepthCameraPerception()
    nav = Navigator(omap)
    robot.settle(0.6)
    nav.set_pose_from_robot(robot)
    return robot, per, nav


def _run_until_done(robot, per, nav, max_sim=60.0):
    tracks = []
    last_sense = -1.0
    last_print = -1.0
    dt = 0.02
    while robot.sim_time < max_sim:
        for _ in range(4):
            robot.update_dynamic_obstacles()
            robot.step()
        if robot.sim_time - last_sense >= 0.08:
            tracks = per.sense(robot.m, robot.d, robot, robot.sim_time)
            last_sense = robot.sim_time
        nav.update(robot, tracks, dt)
        snap = nav.snapshot()
        if snap["status"] in ("arrived", "failed", "stopped"):
            return snap
    return nav.snapshot()


def test_sim_navigation_with_safety_guard(omap, robot):
    from patrol.safety import QuadrupedSafetyGuard

    per = DepthCameraPerception()
    guard = QuadrupedSafetyGuard(robot, omap)
    robot.reset(0.0, 0.0, 0.0)
    robot.settle(0.6)
    nav = Navigator(omap, guard=guard)
    nav.set_pose_from_robot(robot)
    nav.request_goto_point(-2.4, -0.8)
    snap = _run_until_done(robot, per, nav, max_sim=60.0)
    assert snap["status"] == "arrived", snap["message"]
    assert snap["last_result"]["ok"] is True
    assert snap["guard_events"] <= 10
    assert snap["last_result"]["safety_guard_events"] == snap["guard_events"]
    assert robot.touching_static() is False
    assert robot.touching_dynamic() is False


def test_sim_navigates_around_wall_to_left_room(sim_env):
    robot, per, nav = sim_env
    robot.reset(0.0, 0.0, 0.0)
    robot.settle(0.5)
    per.reset()
    nav = Navigator(nav.omap)
    nav.set_pose_from_robot(robot)
    nav.request_goto_point(-2.4, -0.8)
    snap = _run_until_done(robot, per, nav, max_sim=60.0)
    assert snap["status"] == "arrived", snap["message"]
    assert snap["last_result"]["ok"] is True
    assert snap["last_result"]["final_error_m"] <= 0.25
    assert robot.touching_static() is False
    assert robot.touching_dynamic() is False


def test_sim_immediate_stop(sim_env):
    robot, per, nav = sim_env
    robot.reset(0.0, 0.0, 0.0)
    robot.settle(0.5)
    per.reset()
    nav = Navigator(omap=nav.omap)
    nav.set_pose_from_robot(robot)
    nav.request_goto_point(2.6, 2.8)
    for _ in range(100):  # 2 s of sim while walking
        for _ in range(4):
            robot.update_dynamic_obstacles()
            robot.step()
        tracks = per.sense(robot.m, robot.d, robot, robot.sim_time)
        nav.update(robot, tracks, 0.02)
    assert nav.snapshot()["status"] in ("running", "avoiding")
    nav.request_stop()
    for _ in range(25):  # 0.5 s to come to a halt
        for _ in range(4):
            robot.update_dynamic_obstacles()
            robot.step()
        nav.update(robot, [], 0.02)
    assert nav.snapshot()["status"] == "stopped"
    p0 = robot.pose()
    for _ in range(50):  # 1 s later it should stay put
        for _ in range(4):
            robot.update_dynamic_obstacles()
            robot.step()
        nav.update(robot, [], 0.02)
    p1 = robot.pose()
    assert math.hypot(p1[0] - p0[0], p1[1] - p0[1]) < 0.08
