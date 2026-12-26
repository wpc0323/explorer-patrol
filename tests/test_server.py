import json
import shutil
import urllib.error
import urllib.request

import pytest

from patrol.config import DEFAULT_WAYPOINTS_YAML
from patrol.gridmap import make_demo_map
from patrol.navigator import Navigator
from patrol.server import PatrolRuntime, PatrolServer
from patrol.waypoints import WaypointStore

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_navigator import FakeRobot  # noqa: E402


class PublishRobot(FakeRobot):
    def __init__(self, x=0.0, y=0.0, yaw=0.0):
        super().__init__(x, y, yaw)
        self.sim_time = 1.5

    def velocity_world(self):
        return 0.0, 0.0


@pytest.fixture()
def running_server(tmp_path):
    wp_file = tmp_path / "waypoints.yaml"
    shutil.copy(DEFAULT_WAYPOINTS_YAML, wp_file)
    omap = make_demo_map()
    store = WaypointStore.load(wp_file)
    nav = Navigator(omap)
    runtime = PatrolRuntime(omap, store, nav, wp_file, default_waypoints_path=wp_file)
    server = PatrolServer(runtime, host="127.0.0.1", port=0)
    server.start()
    base = f"http://127.0.0.1:{server.port}"
    yield base, runtime, wp_file
    server.shutdown()


def _get(base, path):
    with urllib.request.urlopen(base + path, timeout=5) as r:
        return r.status, r.headers.get("Content-Type", ""), r.read()


def _post(base, path, body):
    req = urllib.request.Request(base + path, data=json.dumps(body).encode(),
                                 headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=5) as r:
            return r.status, json.loads(r.read())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read() or b"{}")


def test_pages_and_map_endpoints(running_server):
    base, runtime, _ = running_server
    s, ct, body = _get(base, "/")
    assert s == 200 and "text/html" in ct and "控制台" in body.decode("utf-8")
    s, ct, body = _get(base, "/annotate")
    assert s == 200 and "标定页" in body.decode("utf-8")
    s, ct, body = _get(base, "/static/common.js")
    assert s == 200 and "javascript" in ct
    s, ct, body = _get(base, "/api/map")
    meta = json.loads(body)
    assert meta["width"] == 160 and meta["resolution"] == 0.05
    assert len(meta["waypoints"]) == 5 and meta["validation"]["ok"] is True
    s, ct, body = _get(base, "/api/map.png")
    assert s == 200 and ct == "image/png" and body[:4] == b"\x89PNG"
    s, _, body = _get(base, "/api/state")
    st = json.loads(body)
    for key in ("sim_time", "pose", "velocity", "obstacles", "fov", "nav", "waypoints"):
        assert key in st
    # traversal guard
    with pytest.raises(urllib.error.HTTPError) as exc:
        _get(base, "/static/..%2Fserver.py")
    assert exc.value.code == 400


def test_goto_flow_and_publish(running_server):
    base, runtime, _ = running_server
    robot = PublishRobot()
    runtime.publish(robot, [{"id": 3, "x": 1.0, "y": 0.5, "age": 0.0, "fading": False}],
                    {"x": 0.3, "y": 0.0, "yaw": 0.0, "hfov_deg": 86.0, "range_m": 4.0, "type": "depth_camera"})
    s, r = _post(base, "/api/goto_point", {"x": 1.0, "y": -1.0})
    assert s == 200 and r["ok"] is True
    runtime.nav.update(robot, [{"id": 3, "x": 1.0, "y": 0.5, "age": 0.0}], 0.02)
    runtime.publish(robot, [{"id": 3, "x": 1.0, "y": 0.5, "age": 0.0, "fading": False}],
                    {"x": 0.3, "y": 0.0, "yaw": 0.0, "hfov_deg": 86.0, "range_m": 4.0, "type": "depth_camera"})
    st = json.loads(_get(base, "/api/state")[2])
    assert st["nav"]["status"] == "running"
    assert st["nav"]["target"]["x"] == pytest.approx(1.0, abs=0.06)
    assert st["obstacles"][0]["id"] == 3
    assert st["fov"]["hfov_deg"] == 86.0
    assert st["pose"] == {"x": 0.0, "y": 0.0, "yaw": 0.0}

    s, r = _post(base, "/api/goto_waypoint", {"name": "W1"})
    assert s == 200 and r["ok"] is True
    s, r = _post(base, "/api/goto_waypoint", {"name": "不存在"})
    assert s == 404 and r["ok"] is False

    s, r = _post(base, "/api/stop", {})
    assert s == 200
    runtime.nav.update(robot, [], 0.02)
    st = json.loads(_get(base, "/api/state")[2])
    assert st["nav"]["status"] == "stopped"


def test_annotate_endpoints(running_server):
    base, runtime, wp_file = running_server
    s, r = _post(base, "/api/annotate/add", {"x": 1.9, "y": 0.8})  # on the pillar
    assert s == 400 and r["ok"] is False
    s, r = _post(base, "/api/annotate/add", {"x": -2.8, "y": 2.9})
    assert s == 200 and r["ok"] is True and r["changed"] == "W6"
    assert r["validation"]["ok"] is True
    # label must be unique
    s, r = _post(base, "/api/annotate/update", {"name": "W6", "label": "北侧通道"})
    assert s == 400
    s, r = _post(base, "/api/annotate/update", {"name": "W6", "label": "西北角落"})
    assert s == 200 and r["ok"] is True
    s, r = _post(base, "/api/annotate/save", {})
    assert s == 200 and r["ok"] is True
    reloaded = WaypointStore.load(wp_file)
    assert len(reloaded.waypoints) == 6
    assert reloaded.find("西北角落").name == "W6"
    # control endpoint sees the new saved point immediately
    meta = json.loads(_get(base, "/api/map")[2])
    assert len(meta["waypoints"]) == 6
    s, r = _post(base, "/api/annotate/delete", {"name": "W6"})
    assert s == 200 and len(r["waypoints"]) == 5
    s, r = _post(base, "/api/annotate/reset", {})
    assert s == 200 and len(r["waypoints"]) == 6  # back to the saved snapshot
    s, r = _post(base, "/api/unknown", {})
    assert s == 404
