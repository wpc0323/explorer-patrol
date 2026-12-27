import math

import pytest

from patrol.arena import ROBOT_START
from patrol.config import ROBOT_RADIUS
from patrol.gridmap import OccupancyMap, read_pgm, make_demo_map, encode_png
from patrol.waypoints import Waypoint, WaypointStore


def test_demo_map_shape_and_roundtrip(tmp_path, omap):
    yml = tmp_path / "m.yaml"
    omap.save(yml, image_name="m.pgm")
    loaded = OccupancyMap.load(yml)
    assert loaded.width == omap.width == 160
    assert loaded.height == omap.height == 160
    assert loaded.resolution == omap.resolution == 0.05
    assert loaded.origin == omap.origin
    assert int((loaded.occ != omap.occ).sum()) == 0
    px = read_pgm(tmp_path / "m.pgm")
    assert px.shape == (160, 160)
    assert len(encode_png(px)) > 50


def test_world_grid_conversion_roundtrip(omap):
    for x, y in [(0.0, 0.0), (2.6, 2.8), (-2.4, -0.8), (3.5, -3.5)]:
        r, c = omap.world_to_grid(x, y)
        wx, wy = omap.grid_to_world(r, c)
        assert abs(wx - x) <= omap.resolution
        assert abs(wy - y) <= omap.resolution


def test_robot_start_is_free(omap):
    x, y, _ = ROBOT_START
    assert omap.is_free(x, y, radius=ROBOT_RADIUS)
    assert omap.clearance_at(x, y) > ROBOT_RADIUS


def test_walls_are_occupied_and_inside_room_is_free(omap):
    assert omap.is_free(0.0, 0.0)
    assert omap.occ[omap.world_to_grid(0.0, 3.9)]  # north wall occupied
    assert omap.occ[omap.world_to_grid(1.9, 0.8)]  # center pillar
    assert omap.occ[omap.world_to_grid(-1.4, -2.0)]  # wall A
    assert not omap.is_free(-2.6, -2.2, radius=ROBOT_RADIUS)  # too close to left pillar


def test_astar_route_is_safe_and_connected(omap):
    pts = omap.astar((0.0, 0.0), (-2.4, -0.8), radius=ROBOT_RADIUS)
    assert pts is not None and len(pts) >= 2
    for i in range(len(pts) - 1):
        assert omap.segment_free(pts[i], pts[i + 1], radius=ROBOT_RADIUS)
    assert math.dist(pts[0], (0.0, 0.0)) <= 0.05
    assert math.dist(pts[-1], (-2.4, -0.8)) <= 0.05
    # must actually go around wall A (length clearly longer than straight line)
    length = sum(math.dist(pts[i], pts[i + 1]) for i in range(len(pts) - 1))
    assert length > math.dist((0.0, 0.0), (-2.4, -0.8)) + 0.5


def test_astar_with_temporary_avoid_disc(omap):
    avoid = [(1.5, 0.0, 0.78)]
    pts = omap.astar((0.0, 0.0), (3.0, 0.0), radius=ROBOT_RADIUS, avoid=avoid)
    assert pts is not None and len(pts) >= 2
    for i in range(len(pts) - 1):
        for k in range(21):
            t = k / 20.0
            x = pts[i][0] + (pts[i + 1][0] - pts[i][0]) * t
            y = pts[i][1] + (pts[i + 1][1] - pts[i][1]) * t
            assert math.hypot(x - 1.5, y - 0.0) > 0.70
    length = sum(math.dist(pts[i], pts[i + 1]) for i in range(len(pts) - 1))
    assert length > 3.05
    # without the temporary disc the same query takes the straight shortcut
    direct = omap.astar((0.0, 0.0), (3.0, 0.0), radius=ROBOT_RADIUS)
    assert direct is not None and len(direct) == 2


def test_astar_avoid_can_still_leave_obstacle_halo(omap):
    # robot sits inside a temporary disc around an obstacle and must still find a way out
    pts = omap.astar((0.0, 0.0), (2.0, -1.0), radius=ROBOT_RADIUS, avoid=[(0.2, 0.0, 0.78)])
    assert pts is not None and len(pts) >= 2


def test_clearance_fallback_when_scipy_missing(monkeypatch, omap):
    import patrol.gridmap as gm

    ref = make_demo_map().clearance.copy()
    monkeypatch.setattr(gm, "distance_transform_edt", None)
    m = make_demo_map()
    fb = m.clearance
    assert fb.shape == ref.shape
    assert (fb[omap.occ] == 0).all()
    mask = ref > 0.2
    rel = abs(fb[mask] - ref[mask]) / ref[mask]
    assert float(rel.mean()) < 0.12          # chamfer fallback is close to exact EDT
    assert m.is_free(0.0, 0.0, radius=0.30)
    assert not m.is_free(1.9, 0.8, radius=0.30)


def test_astar_unreachable_when_walled_in(omap):
    # a point strictly inside the left pillar cannot be reached
    assert omap.astar((0.0, 0.0), (-2.6, -2.2), radius=ROBOT_RADIUS) is None


def test_snap_to_free_moves_click_off_obstacle(omap):
    snapped = omap.snap_to_free(1.9, 0.8, radius=ROBOT_RADIUS, max_dist_m=1.5)
    assert snapped is not None
    assert omap.is_free(*snapped, radius=ROBOT_RADIUS)
    assert omap.snap_to_free(1.9, 0.8, radius=ROBOT_RADIUS, max_dist_m=0.05) is None


def test_waypoints_validation_and_mutations(omap, store):
    assert store.validate(omap)["ok"] is True
    n = len(store.waypoints)
    wp = store.add(-2.8, 2.9, omap)
    assert wp.name == f"W{n + 1}" and wp.label == wp.name
    assert store.validate(omap)["ok"] is True
    # duplicate label rejected and rolled back
    with pytest.raises(ValueError):
        store.update(wp.name, label="北侧通道", omap=omap)
    assert store.waypoints[-1].label == wp.label
    # empty label rejected
    with pytest.raises(ValueError):
        store.update(wp.name, label="   ", omap=omap)
    # clicking a wall is rejected
    with pytest.raises(ValueError):
        store.add(1.9, 0.8, omap)
    # rename + label
    updated = store.update(wp.name, label="西北角落", new_name="corner", omap=omap)
    assert updated.label == "西北角落" and updated.name == "corner"
    store.remove("corner", omap=omap)
    assert len(store.waypoints) == n
    assert store.validate(omap)["ok"] is True


def test_save_and_reload(tmp_path, omap):
    store = WaypointStore([Waypoint("W1", "北侧通道", 2.6, 2.8, "start"),
                           Waypoint("W2", "东北角", 3.0, -1.0, "point")])
    assert store.validate(omap)["ok"]
    path = tmp_path / "wp.yaml"
    store.save(path)
    again = WaypointStore.load(path)
    assert [w.name for w in again.waypoints] == ["W1", "W2"]
    assert again.waypoints[0].label == "北侧通道"
    assert again.find("北侧通道").name == "W1"
    assert again.find("w2").name == "W2"
