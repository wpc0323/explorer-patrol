import json
import math
import sys
import time
import urllib.request
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))
from test_navigator import FakeRobot  # noqa: E402

from patrol.annotation import AnnotationSession  # noqa: E402
from patrol.map3d import Map3D  # noqa: E402
from patrol.gridmap import make_demo_map  # noqa: E402
from patrol.mapping import MappingSession  # noqa: E402
from patrol.navigator import Navigator  # noqa: E402
from patrol.server import PatrolRuntime, PatrolServer  # noqa: E402
from patrol.waypoints import Waypoint  # noqa: E402


def test_smooth_path_rounds_corners_and_stays_safe(omap):
    start, goal = (0.0, 0.0), (-2.6, -0.8)
    raw = omap.astar(start, goal)
    assert raw is not None and len(raw) >= 3
    smooth = omap.smooth_path(raw, radius=0.15, extra=0.02)
    assert len(smooth) >= len(raw)
    assert smooth[0] == pytest.approx(raw[0]) and smooth[-1] == pytest.approx(raw[-1])
    # every smoothed vertex + midpoint must be on safe free cells
    for a, b in zip(smooth[:-1], smooth[1:]):
        for t in (0.0, 0.5, 1.0):
            x = a[0] + (b[0] - a[0]) * t
            y = a[1] + (b[1] - a[1]) * t
            assert omap.is_free(x, y, radius=0.15, extra=0.02)
    # a straight two-point path is returned untouched (no resampling bloat)
    straight = [(0.0, 0.0), (2.0, 0.0)]
    assert omap.smooth_path(straight, radius=0.15, extra=0.02) == straight


def test_continuous_steering_instead_of_stop_and_turn(omap):
    nav = Navigator(omap)
    robot = FakeRobot(0.0, 0.0, 0.0)
    # target ~50 deg to the left (err ~0.88 rad < SPIN_ERR): the old controller would
    # rotate in place (err > 0.45); the continuous controller should drive + steer together
    nav.request_goto_point(1.0, 1.2)
    nav.update(robot, [], 0.02)
    assert nav.snapshot()["status"] == "running"
    assert robot.cmd[0] > 0.0, "should keep moving forward while steering"
    assert robot.cmd[2] > 0.0, "should steer continuously toward the lookahead point"

    # big error (> SPIN_ERR) still rotates in place
    nav2 = Navigator(omap, real_units=True, speed=0.15, turn_cmd=0.4)
    r2 = FakeRobot(0.0, 0.0, 0.0)
    nav2.request_goto_point(0.0, -2.0)
    nav2.update(r2, [], 0.02)
    assert r2.cmd[0] == 0.0 and abs(r2.cmd[2]) == pytest.approx(0.4)


def test_annotation_z_yaw_roundtrip_and_legacy_yaml(omap, tmp_path):
    wp = tmp_path / "wp.yaml"
    s = AnnotationSession(omap, wp)
    p1, c1 = s.add(0.0, 0.0, z=0.0, yaw=0.0)
    assert c1 == 200
    p2, c2 = s.add(1.0, 0.0, z=0.25, yaw=math.pi / 2)
    assert c2 == 200 and p2["waypoints"][1]["z"] == pytest.approx(0.25)
    assert p2["waypoints"][1]["yaw"] == pytest.approx(math.pi / 2, abs=1e-4)
    p3, c3 = s.set_pose("W2", z=0.40, yaw=-math.pi / 2)
    assert c3 == 200 and p3["waypoints"][1]["z"] == pytest.approx(0.40)
    assert p3["waypoints"][1]["yaw"] == pytest.approx(-math.pi / 2, abs=1e-4)
    out, c4 = s.save()
    assert c4 == 200
    raw = yaml.safe_load(wp.read_text(encoding="utf-8"))
    assert raw["waypoints"][1]["z"] == pytest.approx(0.40)
    assert raw["waypoints"][1]["yaw"] == pytest.approx(-math.pi / 2, abs=1e-4)

    # legacy waypoint file without z/yaw still loads with defaults 0
    legacy = tmp_path / "legacy.yaml"
    legacy.write_text(yaml.safe_dump({"waypoints": [
        {"name": "W1", "x": 0.0, "y": 0.0, "label": "起点"},
        {"name": "W2", "x": 1.0, "y": 0.0, "label": "终点"},
    ]}), encoding="utf-8")
    s2 = AnnotationSession(omap, legacy)
    assert len(s2.points) == 2
    assert s2.points[0]["z"] == 0.0 and s2.points[1]["yaw"] == 0.0


class _PubRobot(FakeRobot):
    def __init__(self, x=0.0, y=0.0, yaw=0.0, z=0.37):
        super().__init__(x, y, yaw)
        self._z = z
        self.sim_time = 1.0

    def velocity_world(self):
        return 0.0, 0.0

    def pose_z(self):
        return self._z


@pytest.fixture()
def srv3d(tmp_path):
    omap = make_demo_map()
    wp_file = tmp_path / "waypoints.yaml"
    session = AnnotationSession(omap, wp_file)
    nav = Navigator(omap)
    m3 = Map3D(origin=omap.origin, size_m=omap.width * omap.resolution, resolution=omap.resolution)
    import numpy as np
    m3.integrate(np.array([[0.0, 0.0, 0.0], [0.5, 0.0, 0.0], [1.0, 0.0, 0.25]], dtype=float))
    runtime = PatrolRuntime(omap, session, nav, mapping=MappingSession(out_dir=tmp_path), map3d=m3)
    server = PatrolServer(runtime, host="127.0.0.1", port=0)
    server.start()
    base = f"http://127.0.0.1:{server.port}"
    yield base, runtime
    server.shutdown()


def _getj(base, path):
    with urllib.request.urlopen(base + path, timeout=5) as r:
        return r.status, json.loads(r.read())


def _postj(base, path, body):
    req = urllib.request.Request(base + path, data=json.dumps(body).encode(),
                                 headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=5) as r:
        return r.status, json.loads(r.read())


def test_server_map3d_and_annotate_pose_endpoints(srv3d):
    base, rt = srv3d
    s, p = _getj(base, "/api/map3d")
    assert s == 200 and p["cloud_count"] == 3 and p["width"] == 160
    assert "height_b64" in p and "class_b64" in p and p["map_version"] == rt.map_version

    # add a point without z -> z comes from the active 3D height map (0.25 at 1.0,0.0)
    s, r = _postj(base, "/api/annotate/add", {"x": 1.0, "y": 0.0, "yaw": 1.5708})
    assert s == 200 and r["waypoints"][0]["z"] == pytest.approx(0.25, abs=1e-4)
    assert r["waypoints"][0]["yaw"] == pytest.approx(1.5708, abs=1e-3)
    s, r = _postj(base, "/api/annotate/set_pose", {"name": "W1", "z": 0.4, "yaw": 0.0})
    assert s == 200 and r["waypoints"][0]["z"] == pytest.approx(0.4)

    # capture current robot pose as a new waypoint (x, y, z from height map, yaw from pose)
    rob = _PubRobot(0.0, 0.0, yaw=0.5, z=0.37)
    rt.publish(rob, [], {"x": 0.0, "y": 0.0, "yaw": 0.5, "hfov_deg": 86, "range_m": 4})
    s, r = _postj(base, "/api/annotate/capture", {})
    assert s == 200 and len(r["waypoints"]) == 2
    assert r["waypoints"][1]["yaw"] == pytest.approx(0.5, abs=1e-3)
    # state carries z
    s, st = _getj(base, "/api/state")
    assert st["pose"]["z"] == pytest.approx(0.37, abs=1e-3)
