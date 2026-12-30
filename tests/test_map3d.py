import math

import numpy as np
import pytest

from patrol.map3d import Map3D, raycast_points


def test_map3d_heightmap_cloud_and_roundtrip(tmp_path):
    m = Map3D(origin=(-4.0, -4.0), size_m=8.0, resolution=0.05, cloud_res=0.08)
    # flat floor patch + a ramp + a vertical wall column
    xx, yy = np.meshgrid(np.linspace(-1.0, 1.0, 41), np.linspace(-1.0, 1.0, 41))
    floor = np.column_stack([xx.ravel(), yy.ravel(), np.zeros(xx.size)])
    ramp = np.column_stack([np.linspace(1.5, 2.5, 30), np.full(30, 0.5),
                            np.linspace(0.0, 0.4, 30)])
    wall = np.column_stack([np.full(30, -2.0), np.linspace(-1.0, 1.0, 30),
                            np.linspace(0.0, 1.2, 30)])
    n = m.integrate(np.vstack([floor, ramp, wall]))
    assert n == floor.shape[0] + 60
    assert m.ground_z_at(0.0, 0.0) == pytest.approx(0.0, abs=1e-4)
    assert m.ground_z_at(2.0, 0.5) == pytest.approx(0.2, abs=0.05)
    assert m.ground_z_at(3.5, 3.5, default=-9.0) == pytest.approx(-9.0)
    st = m.stats()
    assert st["points"] > 100 and st["known_cells"] > 50
    assert st["z_max"] == pytest.approx(1.2, abs=0.05)
    p = m.payload(map_version=3, map_name="m3")
    assert p["cloud_count"] == p["stats"]["cloud_payload_points"]
    assert p["map_version"] == 3 and p["map_name"] == "m3"
    assert len(p["cloud_b64"]) > 100 and len(p["height_b64"]) > 100
    cls = np.frombuffer(__import__("base64").b64decode(p["class_b64"]), dtype=np.uint8).reshape(160, 160)
    assert (cls > 0).sum() > 20 and (cls == 1).sum() > 10
    # class 3 includes the vertical wall
    r, c = m.height - 1 - int(math.floor((0.0 - (-4.0)) / 0.05)), int(math.floor((-2.0 + 4.0) / 0.05))
    assert cls[r, c] == 3

    path = tmp_path / "demo.3d.npz"
    m.save(path)
    m2 = Map3D.load(path)
    assert m2.stats()["points"] == m.stats()["points"]
    assert m2.ground_z_at(2.0, 0.5) == pytest.approx(m.ground_z_at(2.0, 0.5), abs=1e-4)
    # integrate more points after load still works
    m2.integrate(np.array([[3.0, -3.0, 0.0]]))
    assert m2.ground_z_at(3.0, -3.0) == pytest.approx(0.0, abs=1e-6)


def test_map3d_clear_and_ground_z_at():
    m = Map3D(origin=(-4.0, -4.0), size_m=8.0, resolution=0.05)
    m.integrate(np.array([[0.0, 0.0, 0.20], [0.0, 0.0, 0.25]]))
    assert m.ground_z_at(0.0, 0.0) == pytest.approx(0.20, abs=1e-4)
    m.clear()
    assert m.stats()["points"] == 0
    assert m.ground_z_at(0.0, 0.0, default=0.0) == 0.0


def test_raycast_points_hits_floor_and_static_geometry(robot):
    pts = raycast_points(robot.m, robot.d, 0.0, 0.0, 0.0, n_az=36, n_rings=8)
    assert pts.shape[0] > 50 and pts.shape[1] == 3
    # floor hits near z=0, wall hits above 0
    zs = pts[:, 2]
    assert (np.abs(zs) < 0.05).sum() > 10
    assert (zs > 0.2).sum() > 10
    # no point should be wildly outside the map
    assert np.abs(pts[:, :2]).max() <= 6.01
