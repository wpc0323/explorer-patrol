import base64
import json
import shutil
import sys
import urllib.error
import urllib.request
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from patrol.annotation import AnnotationSession
from patrol.gridmap import make_demo_map
from patrol.mapping import MappingSession
from patrol.navigator import Navigator
from patrol.real_sensors import (base_points_to_cloud, lidar_points_to_base,
                                 voxel_downsample)
from patrol.server import PatrolRuntime, PatrolServer


def test_voxel_downsample_and_base_cloud_selection():
    # 200 points inside one 8 cm voxel -> one centroid
    pts = np.column_stack([np.linspace(0.0, 0.05, 200), np.zeros(200), np.zeros(200)])
    out = voxel_downsample(pts, voxel=0.08)
    assert out.shape == (1, 3)
    assert out[0, 0] == pytest.approx(float(pts[:, 0].mean()), abs=1e-5)
    big = np.random.default_rng(1).uniform(-2, 2, size=(2000, 3))
    assert voxel_downsample(big, voxel=0.08, max_points=300).shape[0] <= 300

    # base_point cloud keeps the floor (z=-0.40), drops too-high / too-far points
    base = np.array([
        [1.0, 0.0, -0.40],      # floor -> kept (height 0)
        [1.0, 0.1, -0.30],      # low -> kept
        [1.0, 0.2, 0.30],       # 0.70 above ground -> kept
        [1.0, 0.3, 1.80],       # 2.2 above ground -> dropped
        [7.0, 0.0, -0.40],      # beyond cloud range 6 m -> dropped
    ])
    cloud = base_points_to_cloud(base, range_max=6.0, min_height=-0.05, max_height=1.6,
                                 voxel=0.05, max_points=100)
    assert cloud.shape[0] == 3
    zs = np.sort(cloud[:, 2])
    assert zs[0] == pytest.approx(-0.40, abs=1e-4)
    assert zs[-1] == pytest.approx(0.30, abs=1e-4)


def test_lidar_points_to_base_tf_rotation():
    # laser point straight ahead in base frame: identity mount
    mount = {"x": 0.0, "y": 0.0, "z": 0.0, "roll": 0.0, "pitch": 0.0, "yaw": 0.0}
    base = lidar_points_to_base(np.array([[1.0, 2.0, 3.0], [np.nan, 0.0, 0.0]]), mount=mount)
    assert base.shape == (1, 3) and base[0].tolist() == pytest.approx([1.0, 2.0, 3.0])


@pytest.fixture()
def cloud_server(tmp_path):
    omap = make_demo_map()
    wp_file = tmp_path / "waypoints.yaml"
    session = AnnotationSession(omap, wp_file)
    nav = Navigator(omap)
    runtime = PatrolRuntime(omap, session, nav, mapping=MappingSession(out_dir=tmp_path))
    server = PatrolServer(runtime, host="127.0.0.1", port=0)
    server.start()
    yield f"http://127.0.0.1:{server.port}", runtime
    server.shutdown()


def _post(base, path, body):
    req = urllib.request.Request(base + path, data=json.dumps(body).encode(),
                                 headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=5) as r:
            return r.status, json.loads(r.read())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read() or b"{}")


def _get(base, path):
    with urllib.request.urlopen(base + path, timeout=5) as r:
        return r.status, json.loads(r.read())


def test_server_accepts_cloud_b64_and_keeps_latest(cloud_server):
    base, rt = cloud_server
    pts = np.array([[1.0, 2.0, 0.5], [1.1, 2.0, 0.6], [-0.5, 0.25, -0.4]], dtype="<f4")
    b64 = base64.b64encode(pts.tobytes()).decode("ascii")
    s, r = _post(base, "/api/sensor/cloud", {"points_b64": b64, "count": 3,
                                             "frame": "base_link", "source": "test"})
    assert s == 200 and r["ok"] is True and r["seq"] == 1 and r["count"] == 3
    latest = rt.latest_cloud(max_age_s=5.0)
    assert latest is not None and latest["seq"] == 1 and latest["frame"] == "base_link"
    assert latest["points"].shape == (3, 3)
    assert latest["points"] == pytest.approx(pts, abs=1e-6)

    # plain JSON list also accepted
    s, r = _post(base, "/api/sensor/cloud", {"points": [[0.1, 0.2, 0.3]]})
    assert s == 200 and r["seq"] == 2 and r["count"] == 1
    s, g = _get(base, "/api/sensor/cloud")
    assert s == 200 and g["has_cloud"] is True and g["count"] == 1 and g["seq"] == 2

    # invalid payloads rejected
    s, r = _post(base, "/api/sensor/cloud", {"points": []})
    assert s == 400 and r["ok"] is False
    s, r = _post(base, "/api/sensor/cloud", {"points_b64": "not-base64!!"})
    assert s == 400 and r["ok"] is False
