import json
import math
import shutil
import sys
import urllib.error
import urllib.request
from pathlib import Path

import pytest
import yaml

from patrol.annotation import AnnotationSession
from patrol.config import DEFAULT_WAYPOINTS_YAML
from patrol.gridmap import make_demo_map
from patrol.mapping import MappingSession
from patrol.navigator import Navigator
from patrol.server import PatrolRuntime, PatrolServer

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
    session = AnnotationSession(omap, wp_file)
    nav = Navigator(omap)
    runtime = PatrolRuntime(omap, session, nav, mapping=MappingSession(out_dir=tmp_path))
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


class _NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        return None


def test_single_merged_page_and_redirect(running_server):
    base, runtime, _ = running_server
    s, ct, body = _get(base, "/")
    html = body.decode("utf-8")
    assert s == 200 and "text/html" in ct
    assert "控制与标定" in html and "导航模式" in html and "标定模式" in html
    assert "撤销上一点" in html and "校验并保存" in html and "A* 路径校验" in html
    # old /annotate link now redirects to the single page
    opener = urllib.request.build_opener(_NoRedirect)
    with pytest.raises(urllib.error.HTTPError) as exc:
        opener.open(base + "/annotate", timeout=5)
    assert exc.value.code == 302 and exc.value.headers.get("Location") == "/"
    s, ct, body = _get(base, "/static/common.js")
    assert s == 200 and "javascript" in ct


def test_map_payload_with_grid_and_inflation(running_server):
    base, runtime, _ = running_server
    meta = json.loads(_get(base, "/api/map")[2])
    assert meta["width"] == 160 and meta["height"] == 160 and meta["resolution"] == 0.05
    assert meta["origin"] == [-4.0, -4.0]
    assert len(meta["occ_b64"]) > 0 and len(meta["inflated_b64"]) > 0
    assert meta["camera"]["hfov_deg"] == 86.0 and meta["snap_radius"] == pytest.approx(0.12)
    assert meta["loop"] is True and meta["turn_threshold_deg"] == 30.0
    import base64
    occ = base64.b64decode(meta["occ_b64"])
    inf = base64.b64decode(meta["inflated_b64"])
    assert len(occ) == 160 * 160 and len(inf) == 160 * 160
    assert set(occ) <= {0, 1, 2} and set(inf) <= {0, 1}
    assert sum(inf) > 0  # the inflated halo exists


def test_annotate_state_and_actions(running_server):
    base, runtime, wp_file = running_server
    st = json.loads(_get(base, "/api/annotate/state")[2])
    assert st["ok"] is True and st["saved"] is False
    assert [w["name"] for w in st["waypoints"]] == ["W1", "W2", "W3", "W4", "W5"]
    assert [w["kind"] for w in st["waypoints"]][0] == "start"
    assert len(st["legs"]) == 5 and all(l["ok"] and "path" in l for l in st["legs"])

    # click on the pillar -> 400 with the old-style message and full payload
    s, r = _post(base, "/api/annotate/add", {"x": 1.9, "y": 0.8})
    assert s == 400 and r["ok"] is False and "不安全" in r["message"]
    assert len(r["waypoints"]) == 5

    # add a free point
    s, r = _post(base, "/api/annotate/add", {"x": -2.8, "y": 2.9})
    assert s == 200 and r["ok"] is True and r["waypoints"][-1]["name"] == "W6"
    assert len(r["legs"]) == 6 and all(l["ok"] for l in r["legs"])
    # the control state / navigation store sees the new point immediately
    state = json.loads(_get(base, "/api/state")[2])
    assert [w["name"] for w in state["waypoints"]] == ["W1", "W2", "W3", "W4", "W5", "W6"]

    # label conflicts (duplicate label, point name) are rejected
    s, r = _post(base, "/api/annotate/set_label", {"name": "W6", "label": "北侧通道"})
    assert s == 409 and r["ok"] is False and "唯一" in r["message"]
    s, r = _post(base, "/api/annotate/set_label", {"name": "W6", "label": "W1"})
    assert s == 409
    s, r = _post(base, "/api/annotate/set_label", {"name": "W6", "label": "西北角落"})
    assert s == 200 and r["ok"] is True and r["waypoints"][-1]["label"] == "西北角落"

    # undo removes W6; add it back and save
    s, r = _post(base, "/api/annotate/undo", {})
    assert s == 200 and len(r["waypoints"]) == 5
    s, r = _post(base, "/api/annotate/add", {"x": -2.8, "y": 2.9})
    assert s == 200 and r["waypoints"][-1]["name"] == "W6"
    s, r = _post(base, "/api/annotate/save", {})
    assert s == 200 and r["ok"] is True and r["saved"] is True
    doc = yaml.safe_load(wp_file.read_text(encoding="utf-8"))
    assert len(doc["waypoints"]) == 6 and doc["loop"] is True
    assert doc["waypoints"][0]["kind"] == "start"
    assert wp_file.with_suffix(".audit.json").is_file()

    # locked after save
    s, r = _post(base, "/api/annotate/add", {"x": -2.0, "y": 2.9})
    assert s == 409 and r["ok"] is False and "已保存" in r["message"]
    s, r = _post(base, "/api/annotate/set_label", {"name": "W1", "label": "x"})
    assert s == 409
    # reload unlocks and keeps the saved content; clear empties the draft only
    s, r = _post(base, "/api/annotate/reload", {})
    assert s == 200 and r["ok"] is True and r["saved"] is False and len(r["waypoints"]) == 6
    s, r = _post(base, "/api/annotate/clear", {})
    assert s == 200 and r["waypoints"] == []
    assert len(yaml.safe_load(wp_file.read_text(encoding="utf-8"))["waypoints"]) == 6  # file untouched
    s, r = _post(base, "/api/annotate/reload", {})
    assert s == 200 and len(r["waypoints"]) == 6
    s, r = _post(base, "/api/annotate/unknown", {})
    assert s == 404


def test_goto_flow_and_publish(running_server):
    base, runtime, _ = running_server
    robot = PublishRobot()
    obstacle = {"id": 3, "x": 1.0, "y": 0.5, "age": 0.0, "fading": False}
    fov = {"x": 0.3, "y": 0.0, "yaw": 0.0, "hfov_deg": 86.0, "range_m": 4.0, "type": "depth_camera"}
    runtime.publish(robot, [obstacle], fov)

    s, r = _post(base, "/api/goto_point", {"x": 1.0, "y": -1.0})
    assert s == 200 and r["ok"] is True
    runtime.nav.update(robot, [{"id": 3, "x": 1.0, "y": 0.5, "age": 0.0}], 0.02)
    runtime.publish(robot, [obstacle], fov)
    st = json.loads(_get(base, "/api/state")[2])
    assert st["nav"]["status"] == "running"
    assert st["nav"]["target"]["x"] == pytest.approx(1.0, abs=0.06)
    assert st["obstacles"][0]["id"] == 3
    assert st["fov"]["hfov_deg"] == 86.0
    assert st["pose"] == {"x": 0.0, "y": 0.0, "z": 0.0, "yaw": 0.0}

    s, r = _post(base, "/api/goto_waypoint", {"name": "W1"})
    assert s == 200 and r["ok"] is True
    # labels share the same query namespace as names
    s, r = _post(base, "/api/goto_waypoint", {"name": "北侧通道"})
    assert s == 200 and r["ok"] is True
    s, r = _post(base, "/api/goto_waypoint", {"name": "不存在"})
    assert s == 404 and r["ok"] is False

    s, r = _post(base, "/api/stop", {})
    assert s == 200
    runtime.nav.update(robot, [], 0.02)
    st = json.loads(_get(base, "/api/state")[2])
    assert st["nav"]["status"] == "stopped"
    assert _post(base, "/api/nope", {})[0] == 404


def test_mission_endpoint(running_server):
    base, runtime, _ = running_server
    s, r = _post(base, "/api/mission", {"names": [], "loop": True})
    assert s == 400 and r["ok"] is False
    s, r = _post(base, "/api/mission", {"names": ["W1", "不存在"], "loop": True})
    assert s == 404 and r["ok"] is False
    s, r = _post(base, "/api/mission", {"names": ["W3", "W1", "W3"], "loop": True})
    assert s == 200 and r["ok"] is True and r["count"] == 3 and r["loop"] is True
    robot = PublishRobot()
    runtime.nav.update(robot, [], 0.02)
    nav = json.loads(_get(base, "/api/state")[2])["nav"]
    assert nav["status"] == "running"
    assert nav["mission"]["total"] == 3 and nav["mission"]["loop"] is True
    assert nav["mission"]["names"] == ["W3", "W1", "W3"]
    assert nav["target"]["name"] == "W3"
    # stopping clears the mission queue
    _post(base, "/api/stop", {})
    runtime.nav.update(robot, [], 0.02)
    nav = json.loads(_get(base, "/api/state")[2])["nav"]
    assert nav["status"] == "stopped" and nav["mission"] is None


def test_sensor_scan_endpoint(running_server):
    base, runtime, _ = running_server
    ranges = [None] * 360
    ranges[180] = 2.0
    s, r = _post(base, "/api/sensor/scan", {"ranges": ranges, "angle_min": -math.pi,
                                             "angle_increment": 2.0 * math.pi / 360,
                                             "range_max": 6.0})
    assert s == 200 and r["ok"] is True and r["seq"] == 1
    scan = runtime.latest_scan()
    assert scan is not None and scan["seq"] == 1
    assert scan["ranges"][180] == pytest.approx(2.0)
    assert math.isnan(scan["ranges"][0])
    assert runtime.latest_scan(max_age_s=-1.0) is None
    s, r = _post(base, "/api/sensor/scan", {"ranges": []})
    assert s == 400 and r["ok"] is False


def test_mapping_mode_teleop_and_save(running_server):
    base, runtime, wp_file = running_server
    # teleop only works in mapping mode
    s, r = _post(base, "/api/teleop", {"vx": 0.4, "vy": 0.0, "wz": 0.0})
    assert s == 409 and r["ok"] is False
    s, r = _post(base, "/api/mode", {"mode": "bogus"})
    assert s == 400 and r["ok"] is False
    s, r = _post(base, "/api/mode", {"mode": "mapping"})
    assert s == 200 and r["ok"] is True and runtime.active_mode == "mapping"
    st = json.loads(_get(base, "/api/state")[2])
    assert st["mode"] == "mapping"

    s, r = _post(base, "/api/teleop", {"vx": 0.45, "vy": 0.0, "wz": 0.0})
    assert s == 200 and r["ok"] is True and r["teleop_active"] is True
    assert runtime.teleop_command() == pytest.approx((0.45, 0.0, 0.0), abs=1e-6)
    # watchdog: stale teleop command expires
    assert runtime.teleop_command(now=runtime._teleop_until + 0.01) is None
    # clamping
    _post(base, "/api/teleop", {"vx": 5.0, "vy": -5.0, "wz": 9.0})
    assert runtime.teleop_command() == pytest.approx((0.7, -0.7, 0.9), abs=1e-6)
    # zero teleop clears immediately
    _post(base, "/api/teleop", {"vx": 0.0, "vy": 0.0, "wz": 0.0})
    assert runtime.teleop_command() is None
    # leaving mapping mode clears teleop
    _post(base, "/api/teleop", {"vx": 0.3, "vy": 0.0, "wz": 0.0})
    assert runtime.teleop_command() is not None
    s, r = _post(base, "/api/mode", {"mode": "nav"})
    assert s == 200 and runtime.active_mode == "nav" and runtime.teleop_command() is None
    # a navigation request also clears an active teleop
    _post(base, "/api/mode", {"mode": "mapping"})
    _post(base, "/api/teleop", {"vx": 0.3, "vy": 0.0, "wz": 0.0})
    assert runtime.teleop_command() is not None
    s, r = _post(base, "/api/goto_point", {"x": 1.0, "y": -1.0})
    assert s == 200 and runtime.teleop_command() is None

    # mapping state endpoint
    st = json.loads(_get(base, "/api/mapping/state")[2])
    for key in ("width", "height", "resolution", "origin", "known_percent", "free_area_m2",
                "occupied_cells", "scans", "trail", "trail_length_m", "saved_to", "map_b64"):
        assert key in st
    assert st["scans"] == 0 and st["occupied_cells"] == 0

    # empty map cannot be saved; bad name rejected
    s, r = _post(base, "/api/mapping/save", {"name": "mapped_api"})
    assert s == 400 and r["ok"] is False
    s, r = _post(base, "/api/mapping/save", {"name": "bad name!"})
    assert s == 400 and r["ok"] is False

    # simulate a tiny scan result and save it next to the tmp waypoints
    m = runtime.mapping
    m.seen[10:20, 10:20] = True
    m.log_odds[10:20, 10:20] = -1.0
    m.log_odds[10, 10] = 2.0
    m.scans = 3
    st = json.loads(_get(base, "/api/mapping/state")[2])
    assert st["scans"] == 3 and st["occupied_cells"] == 1 and st["known_percent"] > 0.0
    s, r = _post(base, "/api/mapping/save", {"name": "mapped_api"})
    assert s == 200 and r["ok"] is True
    saved = wp_file.parent / "mapped_api.yaml"
    assert saved.is_file() and (wp_file.parent / "mapped_api.pgm").is_file()

    # clear resets everything
    s, r = _post(base, "/api/mapping/clear", {})
    assert s == 200 and r["ok"] is True
    st = json.loads(_get(base, "/api/mapping/state")[2])
    assert st["scans"] == 0 and st["known_percent"] == 0.0


def test_save_map_hot_swaps_map_for_annotate_and_nav(running_server):
    base, runtime, wp_file = running_server
    meta0 = json.loads(_get(base, "/api/map")[2])
    assert meta0["map_version"] == 1
    old_omap = runtime.omap

    # build a tiny real map in the mapping session: free corridor + one wall cell
    m = runtime.mapping
    r0, c0 = m.world_to_grid(0.3, 0.6)
    r1, c1 = m.world_to_grid(2.4, -0.6)
    rr0, rr1 = min(r0, r1), max(r0, r1) + 1
    cc0, cc1 = min(c0, c1), max(c0, c1) + 1
    m.seen[rr0:rr1, cc0:cc1] = True
    m.log_odds[rr0:rr1, cc0:cc1] = -1.0
    rw, cw = m.world_to_grid(2.5, 0.0)
    m.seen[rw, cw] = True
    m.log_odds[rw, cw] = 2.0
    m.scans = 2

    s, r = _post(base, "/api/mapping/save", {"name": "hot_map"})
    assert s == 200 and r["ok"] is True
    assert r["map_version"] == 2 and r["map_name"] == "hot_map"

    # /api/map and /api/state immediately expose the new map (no restart)
    meta1 = json.loads(_get(base, "/api/map")[2])
    assert meta1["map_version"] == 2 and meta1["map_name"] == "hot_map"
    assert meta1["occ_b64"] != meta0["occ_b64"]
    st = json.loads(_get(base, "/api/state")[2])
    assert st["map_version"] == 2 and st["map_name"] == "hot_map"

    # session / navigator are now bound to the new grid, auto-goto enabled
    assert runtime.omap is not old_omap
    assert runtime.session.omap is runtime.omap
    assert runtime.nav.omap is runtime.omap
    assert runtime.nav.goto_enabled is True
    ann_st = json.loads(_get(base, "/api/annotate/state")[2])
    # old demo waypoints are not valid on the partial new map -> draft reset, warned
    assert ann_st["waypoints"] == [] and ann_st["load_warning"]
    assert st["waypoints"] == []

    # annotate + nav work directly on the new map
    s, r = _post(base, "/api/annotate/add", {"x": 0.6, "y": 0.0})
    assert s == 200 and r["ok"] is True and len(r["waypoints"]) == 1
    s, r = _post(base, "/api/goto_point", {"x": 2.0, "y": 0.0})
    assert s == 200 and r["ok"] is True
    robot = PublishRobot(0.6, 0.0, 0.0)
    runtime.nav.update(robot, [], 0.02)
    nav = json.loads(_get(base, "/api/state")[2])["nav"]
    assert nav["status"] == "running" and nav["path"]
