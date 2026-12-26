import json
import shutil

import pytest
import yaml

from patrol.annotation import AnnotationSession
from patrol.config import DEFAULT_WAYPOINTS_YAML
from patrol.gridmap import make_demo_map
from patrol.waypoints import WaypointStore


@pytest.fixture()
def session(tmp_path):
    wp = tmp_path / "waypoints.yaml"
    shutil.copy(DEFAULT_WAYPOINTS_YAML, wp)
    return AnnotationSession(make_demo_map(), wp)


def test_initial_state_loads_saved_points_and_kinds(session):
    payload = session.payload(message="ready")
    assert payload["ok"] is True and payload["saved"] is False
    wps = payload["waypoints"]
    assert [w["name"] for w in wps] == ["W1", "W2", "W3", "W4", "W5"]
    assert wps[0]["kind"] == "start"
    assert all(w["clearance_m"] > 0.38 for w in wps)
    assert len(payload["legs"]) == 5          # loop: 4 legs + closure
    assert all(l["ok"] and len(l["path"]) >= 2 and l["length_m"] > 0 for l in payload["legs"])
    assert payload["legs"][-1]["closed"] is True
    assert payload["total_length_m"] > sum(l["length_m"] for l in payload["legs"][:-1]) - 1e-6


def test_snap_rules(session):
    # safe click snaps to the centre of the same grid cell
    safe, err = session._snap_click(0.01, 0.01)
    assert err is None and abs(safe[0] - 0.0) <= 0.05 and abs(safe[1] - 0.0) <= 0.05
    # click just outside the inflated zone but inside snap radius -> nearest safe cell
    # pillar_center spans x 1.55..2.25, y 0.45..1.15; robot radius 0.38 -> inflated halo around it
    x_edge = 1.55 - 0.40  # 0.40 m left of the pillar: inside inflation, close to the safe border
    snapped, err = session._snap_click(x_edge, 0.8)
    assert err is None
    from patrol.config import ROBOT_RADIUS
    assert session.omap.is_free(*snapped, radius=ROBOT_RADIUS)
    assert ((snapped[0] - x_edge) ** 2 + (snapped[1] - 0.8) ** 2) ** 0.5 <= session.snap_radius + 0.051
    # clicking deep inside a wall cannot be snapped anywhere safe
    _, err = session._snap_click(0.0, 3.9)
    assert err is not None and "不安全" in err
    # outside the map
    _, err = session._snap_click(9.0, 9.0)
    assert err == "点击位置在地图外"


def test_turn_classification():
    sess = AnnotationSession(make_demo_map(), "___nonexistent___.yaml")  # empty session, no file
    sess.points = [
        {"x": 0.0, "y": 0.0, "label": "W1"},
        {"x": 1.0, "y": 0.0, "label": "W2"},
        {"x": 1.0, "y": 1.0, "label": "W3"},
        {"x": 1.9, "y": 1.0, "label": "W4"},
    ]
    sess.loop = False
    sess._refresh()
    kinds = [p["kind"] for p in sess.points]
    assert kinds == ["start", "turn", "turn", "pass"]
    assert sess.points[1]["turn_deg"] == pytest.approx(90.0, abs=1e-6)
    assert sess.points[2]["turn_deg"] == pytest.approx(90.0, abs=1e-6)
    assert sess.points[3]["turn_deg"] is None  # last point without loop has no turn angle
    # with loop enabled the last point gets a turn angle back to W1 as well
    sess.loop = True
    sess._refresh()
    assert sess.points[3]["turn_deg"] is not None and sess.points[3]["turn_deg"] > 30.0
    assert sess.points[3]["kind"] == "turn"


def test_add_undo_clear_and_validation(session):
    payload, code = session.add(1.9, 0.8)       # inside the center pillar
    assert code == 400 and payload["ok"] is False and "不安全" in payload["message"]
    assert len(session.points) == 5

    payload, code = session.add(-2.8, 2.9)
    assert code == 200 and payload["ok"] is True
    assert payload["waypoints"][-1]["name"] == "W6"
    assert payload["waypoints"][-1]["label"] == "W6"
    assert "吸附位移" in payload["message"]
    assert len(payload["legs"]) == 6            # 5 legs + new closure
    assert all(l["ok"] for l in payload["legs"])

    # duplicate label (equal to another point's label) is rejected
    payload, code = session.set_label("W6", "北侧通道")
    assert code == 409 and payload["ok"] is False
    # label equal to another point's name is rejected too (shared namespace)
    payload, code = session.set_label("W6", "W1")
    assert code == 409 and payload["ok"] is False
    # empty label rejected
    payload, code = session.set_label("W6", "   ")
    assert code == 400 and payload["ok"] is False
    # valid label
    payload, code = session.set_label("W6", "西北角落")
    assert code == 200 and payload["waypoints"][-1]["label"] == "西北角落"
    # unknown point
    payload, code = session.set_label("W99", "x")
    assert code == 404

    payload, code = session.undo()
    assert code == 200 and len(payload["waypoints"]) == 5
    payload, code = session.undo()
    assert code == 200 and len(payload["waypoints"]) == 4
    # adding is still valid after undo (ancestry checks pass)
    payload, code = session.add(2.0, -1.2)
    assert code == 200
    # restore a clean editable state via reload of the saved file
    payload, code = session.reload_saved()
    assert code == 200 and len(payload["waypoints"]) == 5

    payload, code = session.clear()
    assert code == 200 and payload["waypoints"] == []
    # saving an empty draft is refused
    payload, code = session.save()
    assert code == 400 and payload["ok"] is False


def test_save_writes_yaml_and_audit_and_locks(session):
    payload, code = session.add(-2.8, 2.9)
    assert code == 200
    payload, code = session.set_label("W6", "西北角落")
    assert code == 200
    payload, code = session.save()
    assert code == 200 and payload["ok"] is True and payload["saved"] is True
    assert "已保存" in payload["message"]

    doc = yaml.safe_load(session.out_path.read_text(encoding="utf-8"))
    assert doc["frame_id"] == "map"
    assert doc["loop"] is True
    assert doc["turn_threshold_deg"] == 30.0
    rows = doc["waypoints"]
    assert [r["name"] for r in rows] == ["W1", "W2", "W3", "W4", "W5", "W6"]
    assert rows[0]["kind"] == "start"
    assert all(r["kind"] in ("start", "turn", "pass") for r in rows)
    assert all("label" in r and "clearance_m" in r and r["clearance_m"] > 0 for r in rows)
    assert rows[-1]["label"] == "西北角落"
    assert "turn_deg" in rows[1]

    audit_path = session.out_path.with_suffix(".audit.json")
    assert audit_path.is_file()
    audit = json.loads(audit_path.read_text(encoding="utf-8"))
    assert audit["ok"] is True
    assert len(audit["legs"]) == 6
    assert all(l["ok"] and len(l["path"]) >= 2 for l in audit["legs"])
    assert audit["total_length_m"] > 0

    # saved draft is locked
    payload, code = session.add(1.0, 1.0)
    assert code == 409 and "已保存" in payload["message"]
    payload, code = session.set_label("W1", "新标签")
    assert code == 409
    payload, code = session.undo()
    assert code == 409
    payload, code = session.clear()
    assert code == 409

    # reload unlocks and matches the saved content
    payload, code = session.reload_saved()
    assert code == 200 and payload["saved"] is False
    assert [w["name"] for w in payload["waypoints"]] == ["W1", "W2", "W3", "W4", "W5", "W6"]
    assert payload["waypoints"][-1]["label"] == "西北角落"

    # saved file remains loadable by the WaypointStore used by navigation
    store = WaypointStore.load(session.out_path)
    assert len(store.waypoints) == 6
    assert store.find("西北角落").name == "W6"
    assert store.find("W4").kind in ("start", "turn", "pass")


def test_bad_existing_file_falls_back_to_empty(tmp_path):
    bad = tmp_path / "bad.yaml"
    bad.write_text("waypoints:\n- name: A\n  x: 1.9\n  y: 0.8\n", encoding="utf-8")
    sess = AnnotationSession(make_demo_map(), bad)
    assert sess.points == []
    assert sess.load_warning
    payload = sess.payload(message="ready")
    assert payload["ok"] is True and payload["waypoints"] == []
