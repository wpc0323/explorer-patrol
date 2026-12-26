import math

import mujoco
import pytest

from patrol.arena import DYNAMIC_OBSTACLES
from patrol.config import OBSTACLE_MEMORY_S, ROBOT_RADIUS
from patrol.perception import DepthCameraPerception
from patrol.robot import QuadrupedSim


@pytest.fixture(scope="module")
def robot():
    return QuadrupedSim()


def _place(robot, name, x, y):
    ob = next(o for o in DYNAMIC_OBSTACLES if o.name == name)
    body_id = robot.m.body(f"dyn_{name}").id
    adr = robot.m.body_mocapid[body_id]
    robot.d.mocap_pos[adr] = [x, y, ob.height / 2.0]
    mujoco.mj_forward(robot.m, robot.d)


def _park_all(robot):
    _place(robot, "walker_a", 20.0, 20.0)
    _place(robot, "walker_b", 25.0, 25.0)


def test_detects_dynamic_obstacle_in_front(robot):
    robot.reset(0.0, 0.0, 0.0)
    _place(robot, "walker_a", 2.0, 0.0)
    _park_all_except(robot, "walker_a")
    per = DepthCameraPerception()
    tracks = per.sense(robot.m, robot.d, robot, 0.0)
    assert len(tracks) == 1
    tr = tracks[0]
    assert math.hypot(tr["x"] - 2.0, tr["y"] - 0.0) < 0.30
    assert tr["age"] == 0.0 and tr["fading"] is False


def _park_all_except(robot, keep):
    for ob in DYNAMIC_OBSTACLES:
        if ob.name != keep:
            _place(robot, ob.name, 20.0 + 5 * DYNAMIC_OBSTACLES.index(ob), 20.0)


def test_track_follows_moving_obstacle_and_keeps_id(robot):
    robot.reset(0.0, 0.0, 0.0)
    _park_all_except(robot, "walker_a")
    per = DepthCameraPerception()
    _place(robot, "walker_a", 1.4, -0.1)
    t1 = per.sense(robot.m, robot.d, robot, 0.0)
    assert len(t1) == 1
    tid = t1[0]["id"]
    for i, (ox, oy) in enumerate([(1.55, 0.0), (1.7, 0.1), (1.85, 0.2)], start=1):
        _place(robot, "walker_a", ox, oy)
        t = per.sense(robot.m, robot.d, robot, 0.1 * i)
        assert len(t) == 1, f"step {i}: {t}"
        assert t[0]["id"] == tid
        assert math.hypot(t[0]["x"] - ox, t[0]["y"] - oy) < 0.30
        assert t[0]["fading"] is False


def test_fades_and_disappears_after_leaving_fov(robot):
    robot.reset(0.0, 0.0, 0.0)
    _park_all_except(robot, "walker_a")
    _place(robot, "walker_a", 2.0, 0.0)
    per = DepthCameraPerception()
    t0 = per.sense(robot.m, robot.d, robot, 0.0)
    assert len(t0) == 1
    # robot turns around: obstacle is now behind the robot
    robot.reset(0.0, 0.0, math.pi)
    t1 = per.sense(robot.m, robot.d, robot, 0.3)
    assert len(t1) == 1 and t1[0]["fading"] is True and t1[0]["age"] == pytest.approx(0.3, abs=1e-6)
    t2 = per.sense(robot.m, robot.d, robot, OBSTACLE_MEMORY_S + 0.05)
    assert t2 == []


def test_outside_fov_is_not_detected(robot):
    robot.reset(0.0, 0.0, 0.0)
    _park_all_except(robot, "walker_a")
    _place(robot, "walker_a", 0.0, 2.0)  # 90 deg to the left, outside 86 deg FOV
    per = DepthCameraPerception()
    assert per.sense(robot.m, robot.d, robot, 0.0) == []


def test_occluded_by_static_pillar(robot):
    robot.reset(0.0, 0.8, 0.0)  # facing east; center pillar spans x 1.55..2.25, y 0.45..1.15
    _park_all_except(robot, "walker_a")
    per = DepthCameraPerception()
    _place(robot, "walker_a", 3.0, 0.8)  # hidden behind pillar
    assert per.sense(robot.m, robot.d, robot, 0.0) == []
    _place(robot, "walker_a", 1.2, 0.8)  # steps out in front of the pillar
    t = per.sense(robot.m, robot.d, robot, 0.1)
    assert len(t) == 1 and math.hypot(t[0]["x"] - 1.2, t[0]["y"] - 0.8) < 0.32


def test_static_walls_do_not_become_red_dots(robot):
    robot.reset(0.0, 0.0, math.pi / 2)  # facing north wall
    _park_all(robot)
    per = DepthCameraPerception()
    assert per.sense(robot.m, robot.d, robot, 0.0) == []


def test_two_obstacles_get_two_ids(robot):
    robot.reset(0.0, 0.0, 0.0)
    _place(robot, "walker_a", 2.0, 0.5)
    _place(robot, "walker_b", 2.0, -0.5)
    per = DepthCameraPerception()
    t = per.sense(robot.m, robot.d, robot, 0.0)
    assert len(t) == 2 and len({x["id"] for x in t}) == 2


def test_fov_matches_camera_mount(robot):
    robot.reset(0.0, 0.0, 0.3)
    per = DepthCameraPerception()
    fov = per.fov(robot)
    assert fov["hfov_deg"] == pytest.approx(86.0)
    assert fov["range_m"] == pytest.approx(4.0)
    assert fov["yaw"] == pytest.approx(0.3, abs=1e-3)
    cx, cy, _ = robot.camera_pose()
    assert fov["x"] == pytest.approx(cx, abs=1e-3) and fov["y"] == pytest.approx(cy, abs=1e-3)
    # camera is mounted 0.33 m in front of the trunk along the heading
    assert cx == pytest.approx(0.33 * math.cos(0.3), abs=1e-2)
    assert cy == pytest.approx(0.33 * math.sin(0.3), abs=1e-2)
