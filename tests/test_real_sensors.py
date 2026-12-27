import math

import numpy as np
import pytest

from patrol.gridmap import make_demo_map
from patrol.mapping import MappingSession
from patrol.real_sensors import (
    BASE_LINK_GROUND_Z,
    LASER_TF,
    ScanPerception,
    _rot_matrix,
    lidar_points_to_scan,
)

MOUNT_ID = {"x": 0.0, "y": 0.0, "z": 0.0, "roll": 0.0, "pitch": 0.0, "yaw": 0.0}


def test_lidar_points_to_scan_bins_and_height_filter():
    # base_link z: ground is -0.40; obstacles 0.50 m above ground are at z = 0.10
    pts = np.array([
        [2.0, 0.0, 0.10],      # east  -> bin 180
        [0.0, 2.0, 0.10],      # north -> bin 270
        [2.5, 2.5, 0.10],      # 45 deg -> bin 225
        [1.0, 0.0, BASE_LINK_GROUND_Z],  # ground point -> dropped
        [9.0, 0.0, 0.10],      # beyond range_max -> dropped
    ])
    scan = lidar_points_to_scan(pts, mount=MOUNT_ID, n_bins=360, range_max=8.0)
    assert scan.shape == (360,)
    assert scan[180] == pytest.approx(2.0, abs=1e-3)
    assert scan[270] == pytest.approx(2.0, abs=1e-3)
    assert scan[225] == pytest.approx(math.hypot(2.5, 2.5), abs=1e-3)
    assert math.isnan(scan[0])
    scan2 = lidar_points_to_scan(np.array([[2.0, 0.0, 0.10], [1.0, 0.0, 0.10]]),
                                 mount=MOUNT_ID, n_bins=360)
    assert scan2[180] == pytest.approx(1.0, abs=1e-3)


def test_pointcloud2_binary_parser():
    from types import SimpleNamespace
    from scripts.real_sensor_bridge import pointcloud2_to_xyz

    pts = np.array([[1.0, 2.0, 0.1], [3.0, 4.0, 0.2], [0.0, 0.0, 0.0]], dtype=np.float32)
    fields = [SimpleNamespace(name="x", offset=0, datatype=7),
              SimpleNamespace(name="y", offset=4, datatype=7),
              SimpleNamespace(name="z", offset=8, datatype=7)]
    msg = SimpleNamespace(fields=fields, point_step=12, width=3, height=1, data=pts.tobytes())
    xyz = pointcloud2_to_xyz(msg)
    assert xyz.shape == (2, 3)          # the all-zero point is dropped
    assert xyz[0] == pytest.approx([1.0, 2.0, 0.1], abs=1e-5)
    assert xyz[1] == pytest.approx([3.0, 4.0, 0.2], abs=1e-5)


def test_livox_custom_msg_parser_and_unit_autodetect():
    from types import SimpleNamespace
    from scripts.real_sensor_bridge import livox_custom_to_xyz

    mm = SimpleNamespace(points=[SimpleNamespace(x=1000.0, y=0.0, z=100.0),
                                 SimpleNamespace(x=0.0, y=0.0, z=0.0)])
    xyz = livox_custom_to_xyz(mm)
    assert xyz.shape == (1, 3)
    assert xyz[0] == pytest.approx([1.0, 0.0, 0.1], abs=1e-6)   # mm -> m auto-converted
    metres = SimpleNamespace(points=[SimpleNamespace(x=2000.0 / 1000.0, y=0.0, z=0.1)])
    assert livox_custom_to_xyz(metres)[0] == pytest.approx([2.0, 0.0, 0.1], abs=1e-6)
    huge = SimpleNamespace(points=[SimpleNamespace(x=2500.0, y=1500.0, z=300.0)])
    assert livox_custom_to_xyz(huge)[0] == pytest.approx([2.5, 1.5, 0.3], abs=1e-6)


def test_lidar_mount_tf_maps_laser_frame_to_base():
    rot = _rot_matrix(LASER_TF["roll"], LASER_TF["pitch"], LASER_TF["yaw"])
    target_base = np.array([2.0, 0.0, 0.10])
    trans = np.array([LASER_TF["x"], LASER_TF["y"], LASER_TF["z"]])
    p_laser = (rot.T @ (target_base - trans)).reshape(1, 3)
    scan = lidar_points_to_scan(p_laser, n_bins=360)
    assert scan[180] == pytest.approx(2.0, abs=0.02)


def test_integrate_scan_builds_occupancy_and_saves(tmp_path):
    m = MappingSession(out_dir=tmp_path)
    n = 360
    ranges = np.full(n, np.nan, dtype=np.float32)
    ranges[180] = 2.0   # east  -> hit at (2, 0)
    ranges[90] = 3.0    # north -> hit at (0, 3)
    m.integrate_scan(0.0, 0.0, 0.0, ranges, -math.pi, 2.0 * math.pi / n)
    st = m.state()
    assert st["scans"] == 1 and st["occupied_cells"] >= 2
    occ, unknown = m.occupancy_arrays()
    r, c = m.world_to_grid(2.0, 0.0)
    assert occ[max(0, r - 1):r + 2, max(0, c - 1):c + 2].any()
    r, c = m.world_to_grid(1.0, 0.0)
    assert not occ[r, c] and not unknown[r, c]
    r, c = m.world_to_grid(-2.0, 0.0)
    assert unknown[r, c]
    payload, code = m.save("scan_map")
    assert code == 200 and payload["ok"] is True
    assert (tmp_path / "scan_map.yaml").is_file()


def test_scan_perception_detects_offmap_objects_only():
    omap = make_demo_map()
    per = ScanPerception(omap, memory_s=0.8)
    n = 360
    step = 2.0 * math.pi / n

    def frame(with_obj=True):
        r = np.full(n, np.nan, dtype=np.float32)
        r[270] = 3.8                 # north wall (on the map) -> static, no red dot
        if with_obj:
            for d in (-1, 0, 1):     # off-map object at (1.0, 0.0) spanning 3 bins
                r[(180 + d) % n] = 1.0
        return r

    # one-frame/short blips are not confirmed: needs min_hits=3 consecutive scans
    assert per.update((0.0, 0.0, 0.0), frame(), -math.pi, step, sim_time=0.0, range_max=6.0) == []
    assert per.update((0.0, 0.0, 0.0), frame(), -math.pi, step, sim_time=0.2, range_max=6.0) == []
    t1 = per.update((0.0, 0.0, 0.0), frame(), -math.pi, step, sim_time=0.4, range_max=6.0)
    assert len(t1) == 1
    assert math.hypot(t1[0]["x"] - 1.0, t1[0]["y"]) < 0.25
    tid = t1[0]["id"]
    t2 = per.update((0.0, 0.0, 0.0), frame(), -math.pi, step, sim_time=0.6, range_max=6.0)
    assert len(t2) == 1 and t2[0]["id"] == tid and t2[0]["fading"] is False

    wall_only = frame(with_obj=False)
    t3 = per.update((0.0, 0.0, 0.0), wall_only, -math.pi, step, sim_time=0.9, range_max=6.0)
    assert len(t3) == 1 and t3[0]["fading"] is True
    t4 = per.update((0.0, 0.0, 0.0), wall_only, -math.pi, step, sim_time=1.6, range_max=6.0)
    assert t4 == []


def test_scan_perception_ignores_points_near_mapped_clutter():
    # live scan hitting static clutter whose mapped cells are sparse/noisy:
    # a point within map_tol_m (0.35) of an occupied cell is NOT a red dot
    omap = make_demo_map()
    per = ScanPerception(omap, memory_s=0.8, min_hits=1, min_cluster_points=1)
    n = 360
    step = 2.0 * math.pi / n
    r = np.full(n, np.nan, dtype=np.float32)
    ang = math.atan2(0.6, 1.3)      # (1.3, 0.6) is 0.28 m from the pillar's map cells
    idx = int(round((ang + math.pi) / step)) % n
    for d in (-1, 0, 1):
        r[(idx + d) % n] = math.hypot(1.3, 0.6)
    assert per.update((0.0, 0.0, 0.0), r, -math.pi, step, sim_time=0.0, range_max=6.0) == []


def test_scan_perception_no_red_dots_without_map_or_in_unknown_area():
    from patrol.arena import MAP_ORIGIN, MAP_RESOLUTION, MAP_SIZE
    from patrol.gridmap import OccupancyMap

    n = int(round(MAP_SIZE / MAP_RESOLUTION))
    n_bins = 360
    step = 2.0 * math.pi / n_bins
    ranges = np.full(n_bins, np.nan, dtype=np.float32)
    for k in range(0, n_bins, 9):
        ranges[k] = 1.5
    # completely blank map (before any mapping): never a red dot
    blank = OccupancyMap(occ=np.zeros((n, n), dtype=bool), unknown=np.ones((n, n), dtype=bool),
                         resolution=MAP_RESOLUTION, origin=MAP_ORIGIN)
    per_blank = ScanPerception(blank, memory_s=0.8)
    assert per_blank.update((0.0, 0.0, 0.0), ranges, -math.pi, step, sim_time=0.0) == []

    # partially mapped: only a free corridor along +x is known, everything else unknown
    omap = make_demo_map()
    omap.occ[:] = False
    omap.unknown[:] = True
    r0, c0 = omap.world_to_grid(0.3, 0.4)
    r1, c1 = omap.world_to_grid(2.0, -0.4)
    omap.unknown[min(r0, r1):max(r0, r1) + 1, min(c0, c1):max(c0, c1) + 1] = False
    per = ScanPerception(omap, memory_s=0.8)
    scan = np.full(n_bins, np.nan, dtype=np.float32)
    for d in (-1, 0, 1):
        scan[(180 + d) % n_bins] = 1.2                # (1.2, 0.0) inside mapped free corridor
    ang_unk = math.atan2(2.0, 0.5)
    i_unk = int(round((ang_unk + math.pi) / step)) % n_bins
    scan[i_unk] = math.hypot(0.5, 2.0)                # (0.5, 2.0) lies in the unknown area
    tracks = []
    for k in range(3):
        tracks = per.update((0.0, 0.0, 0.0), scan, -math.pi, step, sim_time=0.1 * k, range_max=6.0)
    assert len(tracks) == 1
    assert math.hypot(tracks[0]["x"] - 1.2, tracks[0]["y"]) < 0.25


def test_scan_red_dot_ids_are_compact():
    omap = make_demo_map()
    per = ScanPerception(omap, memory_s=0.8)
    n = 360
    step = 2.0 * math.pi / n

    def scan_at(points):
        ranges = np.full(n, np.nan, dtype=np.float32)
        for (x, y) in points:
            ang = math.atan2(y, x)
            idx = int(round((ang + math.pi) / step)) % n
            rng = math.hypot(x, y)
            for d in (-1, 0):            # 2 bins per object -> valid cluster
                ranges[(idx + d) % n] = rng
        return ranges

    def feed(points, t):
        return per.update((0.0, 0.0, 0.0), scan_at(points), -math.pi, step, sim_time=t,
                          range_max=6.0)

    both = [(0.9, 0.4), (0.9, -0.4)]
    assert feed(both, 0.0) == [] and feed(both, 0.1) == []
    t1 = feed(both, 0.2)
    assert [t["id"] for t in t1] == [1, 2]
    # one dot gone (and the other re-seen after memory expiry) -> remaining is #1
    t2 = feed([(0.9, -0.4)], 1.2)
    assert len(t2) == 1 and t2[0]["id"] == 1
    # all gone -> empty; then a fresh dot appears and is confirmed -> starts at #1
    t3 = feed([], 2.2)
    assert t3 == []
    assert feed([(1.0, 0.0)], 2.3) == [] and feed([(1.0, 0.0)], 2.4) == []
    t4 = feed([(1.0, 0.0)], 2.5)
    assert len(t4) == 1 and t4[0]["id"] == 1
