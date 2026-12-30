import math
from pathlib import Path

import numpy as np
import pytest

from patrol.map3d import Map3D
from patrol.navigator import Navigator

ROOT = Path(__file__).resolve().parent.parent
DEMO_TERRAIN_YAML = ROOT / "maps" / "demo_terrain.yaml"
DEMO_TERRAIN_3D = ROOT / "maps" / "demo_terrain.3d.npz"


class _FakeRobot:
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


def _floor(m, x0, x1, y0, y1, z=0.0, step=0.025):
    xs = np.arange(x0, x1 + 1e-6, step)
    ys = np.arange(y0, y1 + 1e-6, step)
    xx, yy = np.meshgrid(xs, ys)
    return np.column_stack([xx.ravel(), yy.ravel(), np.full(xx.size, z)])


def _cell(m, x, y):
    c = int(math.floor((x - m.origin[0]) / m.resolution))
    r = m.height - 1 - int(math.floor((y - m.origin[1]) / m.resolution))
    return r, c


def test_ramp_classification_and_slope_limit():
    # 14 deg ramp rising along +x from z=0 at x=-1 to z=0.5 at x=1
    m2 = Map3D(origin=(-4, -4), size_m=8, resolution=0.05)
    xs = np.arange(-1.0, 1.0 + 1e-6, 0.025)
    ys = np.arange(0.5, 2.5 + 1e-6, 0.025)
    xx, yy = np.meshgrid(xs, ys)
    zz = (xx + 1.0) * 0.25
    m2.integrate(np.column_stack([xx.ravel(), yy.ravel(), zz.ravel()]))
    ha = m2.height_arrays(max_slope_deg=30.0)
    r, c = _cell(m2, 0.0, 1.5)
    assert ha["class"][r, c] in (2, 4)
    assert ha["class"][r, c] != 3
    r2, c2 = _cell(m2, 0.9, 1.5)
    assert ha["z_min"][r2, c2] == pytest.approx(0.475, abs=0.05)
    # with a tighter max slope (10 deg) the smooth 14 deg ramp must be blocked
    ha_tight = m2.height_arrays(max_slope_deg=10.0)
    assert ha_tight["class"][r, c] == 3
    assert ha_tight["class"][r2, c2] == 3


def test_arch_overhang_passable_low_ceiling_blocked():
    # floor + high lintel above the same cell -> arch interior stays passable
    m = Map3D(origin=(-4, -4), size_m=8, resolution=0.05)
    m.integrate(_floor(m, -1.0, 1.0, -1.0, 1.0))
    lintel = np.column_stack([np.full(20, 0.0), np.full(20, 0.0), np.linspace(0.95, 1.15, 20)])
    m.integrate(lintel)
    ha = m.height_arrays(min_ceiling_m=0.55)
    r, c = _cell(m, 0.0, 0.0)
    assert ha["class"][r, c] == 1 and ha["ceiling_clear"][r, c] >= 0.9
    # low bar at 0.35 m -> blocked
    m2 = Map3D(origin=(-4, -4), size_m=8, resolution=0.05)
    m2.integrate(_floor(m2, -1.0, 1.0, -1.0, 1.0))
    m2.integrate(np.column_stack([np.full(10, 0.0), np.full(10, 0.0), np.linspace(0.35, 0.45, 10)]))
    ha2 = m2.height_arrays(min_ceiling_m=0.55)
    r2, c2 = _cell(m2, 0.0, 0.0)
    assert ha2["class"][r2, c2] == 3


def test_step_height_limit_small_step_passable_large_step_blocked():
    # small 0.10 m step -> passable as stairs/ramp edge, large 0.30 m step -> blocked
    def build(step_h):
        m = Map3D(origin=(-4, -4), size_m=8, resolution=0.05)
        xs = np.arange(-0.6, 0.6 + 1e-6, 0.025)
        ys = np.arange(-0.25, 0.25 + 1e-6, 0.025)
        xx, yy = np.meshgrid(xs, ys)
        zz = np.where(xx > 0.0, step_h, 0.0)
        m.integrate(np.column_stack([xx.ravel(), yy.ravel(), zz.ravel()]))
        return m

    m_ok = build(0.10)
    ha = m_ok.height_arrays(max_step_m=0.16, max_slope_deg=30.0)
    r, c = _cell(m_ok, 0.03, 0.0)
    assert ha["class"][r, c] != 3
    m_bad = build(0.30)
    ha2 = m_bad.height_arrays(max_step_m=0.16, max_slope_deg=30.0)
    assert ha2["class"][r, c] == 3


@pytest.mark.skipif(not DEMO_TERRAIN_YAML.is_file(), reason="run scripts/make_terrain_map.py first")
def test_terrain_demo_map_25d_planning_and_z_path():
    from patrol.gridmap import OccupancyMap

    omap = OccupancyMap.load(DEMO_TERRAIN_YAML)
    m3 = Map3D.load(DEMO_TERRAIN_3D)
    st = m3.stats()
    tc = st["terrain_counts"]
    assert tc["1"] > 1000 and tc["2"] > 50 and tc["3"] > 50 and tc["4"] > 50

    # arch route: direct straight line through the tunnel (passable because ceiling is high)
    nav = Navigator(omap, map3d=m3, real_units=True, speed=0.2)
    rob = _FakeRobot(0.0, 0.0, 0.0)
    nav.request_goto_point(3.0, 0.0)
    nav.update(rob, [], 0.02)
    snap = nav.snapshot()
    assert snap["status"] == "running"
    assert snap["terrain"]["has_map3d"] is True
    assert len(snap["path"]) == 2
    # path3d carries z for each path point
    assert len(snap["path3d"]) == len(snap["path"])
    for p2, p3 in zip(snap["path"], snap["path3d"]):
        assert p3[0] == pytest.approx(p2[0], abs=1e-3) and p3[1] == pytest.approx(p2[1], abs=1e-3)

    # ramp top: path must climb (last z ~0.30) and intermediate z changes gradually
    nav = Navigator(omap, map3d=m3, real_units=True, speed=0.2)
    nav.request_goto_point(-2.2, 1.6)
    nav.update(_FakeRobot(), [], 0.02)
    snap = nav.snapshot()
    assert snap["status"] == "running"
    zs = [p[2] for p in snap["path3d"]]
    assert zs[-1] == pytest.approx(0.30, abs=0.08)
    assert min(zs) == pytest.approx(0.0, abs=0.03)
    assert max(zs) - min(zs) > 0.2

    # stairs top: allowed because 0.11 m risers <= max_step; z rises to ~0.55
    nav = Navigator(omap, map3d=m3, real_units=True, speed=0.2)
    nav.request_goto_point(-1.9, -1.7)
    nav.update(_FakeRobot(), [], 0.02)
    snap = nav.snapshot()
    assert snap["status"] == "running"
    assert snap["path3d"][-1][2] == pytest.approx(0.55, abs=0.08)

    # target inside the tall block is unreachable (its top plateau is ringed by blocked edges)
    nav = Navigator(omap, map3d=m3, real_units=True, speed=0.2)
    nav.request_goto_point(2.7, -2.2)
    nav.update(_FakeRobot(), [], 0.02)
    snap = nav.snapshot()
    assert snap["status"] == "failed"
