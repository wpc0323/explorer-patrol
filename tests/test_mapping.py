import base64
import math

import mujoco
import pytest

from patrol.arena import DYNAMIC_OBSTACLES
from patrol.config import ROBOT_RADIUS
from patrol.gridmap import OccupancyMap
from patrol.mapping import MappingSession
from patrol.scene import build_arena_only_xml


class PoseRobot:
    """Minimal robot stand-in exposing what MappingSession.scan needs."""

    def __init__(self):
        self._pose = (0.0, 0.0, 0.0)
        self.sim_time = 0.0

    def pose(self):
        return self._pose


@pytest.fixture(scope="module")
def arena(tmp_path_factory):
    """Lightweight arena-only physics model (no robot meshes -> tiny memory footprint)."""
    xml = tmp_path_factory.mktemp("arena") / "arena_only.xml"
    build_arena_only_xml(xml)
    model = mujoco.MjModel.from_xml_path(str(xml))
    data = mujoco.MjData(model)
    return model, data


def _scan_from(mapping: MappingSession, arena, x: float, y: float, yaw: float = 0.0):
    model, data = arena
    mujoco.mj_forward(model, data)   # arena-only model has no robot body/free joint
    robot = PoseRobot()
    robot._pose = (x, y, yaw)
    mapping.scan(robot, model, data)


def _place_obstacle(arena, name: str, x: float, y: float):
    model, data = arena
    ob = next(o for o in DYNAMIC_OBSTACLES if o.name == name)
    body_id = model.body(f"dyn_{name}").id
    adr = model.body_mocapid[body_id]
    data.mocap_pos[adr] = [x, y, ob.height / 2.0]


def test_single_scan_marks_free_occupied_unknown(arena):
    m = MappingSession()
    _scan_from(m, arena, 0.0, 0.0)
    st = m.state()
    assert st["scans"] == 1
    assert 0.0 < st["known_fraction"] < 1.0
    assert st["occupied_cells"] > 50
    occ, unknown = m.occupancy_arrays()
    # walls visible from the centre are hit as occupied cells: east / north / south
    # walls, and wall_A (which blocks the view to the west wall at y = 0)
    for wx, wy in [(3.78, 0.0), (0.0, 3.78), (0.0, -3.78), (-1.32, 0.0)]:
        r, c = m.world_to_grid(wx, wy)
        assert occ[max(0, r - 2):r + 3, max(0, c - 2):c + 3].any(), (wx, wy)
    # a point 1.2 m east is swept free, an unvisited corner behind a wall is unknown
    r, c = m.world_to_grid(1.2, 0.0)
    assert not occ[r, c] and not unknown[r, c]
    r, c = m.world_to_grid(-3.5, 3.5)
    assert unknown[r, c]
    assert unknown.any()


def test_dynamic_obstacle_is_transparent(arena):
    m = MappingSession()
    _place_obstacle(arena, "walker_a", 0.9, 0.0)
    _place_obstacle(arena, "walker_b", 20.0, 20.0)
    model, data = arena
    mujoco.mj_forward(model, data)
    _scan_from(m, arena, 0.0, 0.0)
    occ, _ = m.occupancy_arrays()
    r, c = m.world_to_grid(0.9, 0.0)
    assert not occ[r - 1:r + 2, c - 1:c + 2].any(), "dynamic obstacle must not become an occupied cell"
    r, c = m.world_to_grid(3.78, 0.0)
    assert occ[max(0, r - 2):r + 3, max(0, c - 2):c + 3].any(), "ray should continue to the wall behind the walker"


def test_multi_pose_mapping_save_and_reload(arena, tmp_path):
    m = MappingSession(out_dir=tmp_path)
    poses = [(0.0, 0.0, 0.0), (2.4, 2.6, 0.0), (2.6, -1.2, 1.2), (-0.3, 2.8, 0.0),
             (-2.4, -0.8, 0.0), (-2.4, 3.0, -1.0), (0.0, -2.8, 0.0), (2.4, -3.0, 0.0)]
    for x, y, yaw in poses:
        _scan_from(m, arena, x, y, yaw)
    st = m.state()
    assert st["known_percent"] > 60.0
    assert len(st["trail"]) == len(poses)
    assert st["trail_length_m"] > 5.0
    assert "map_b64" in st and len(base64.b64decode(st["map_b64"])) > 50

    payload, code = m.save("mapped_test")
    assert code == 200 and payload["ok"] is True
    assert "mapped_test" in payload["message"]
    yaml_path = tmp_path / "mapped_test.yaml"
    pgm_path = tmp_path / "mapped_test.pgm"
    assert yaml_path.is_file() and pgm_path.is_file()
    loaded = OccupancyMap.load(yaml_path)
    assert loaded.width == 160 and loaded.height == 160
    assert loaded.resolution == 0.05 and loaded.origin == (-4.0, -4.0)
    # mapped walls/pillar surfaces exist, the start area is safe, and A* works on the mapped grid
    r, c = loaded.world_to_grid(0.0, 3.82)          # north wall inner surface
    assert loaded.occ[max(0, r - 2):r + 3, max(0, c - 5):c + 6].any()
    r, c = loaded.world_to_grid(1.9, 0.8)           # centre pillar (surface cells around it)
    assert loaded.occ[max(0, r - 10):r + 11, max(0, c - 10):c + 11].any()
    assert loaded.is_free(0.0, 0.0, radius=ROBOT_RADIUS)
    path = loaded.astar((0.0, 0.0), (2.4, 2.6), radius=ROBOT_RADIUS)
    assert path is not None and len(path) >= 2


def test_save_validation_and_clear(tmp_path):
    m = MappingSession(out_dir=tmp_path)
    payload, code = m.save("mapped_empty")
    assert code == 400 and payload["ok"] is False and "空" in payload["message"]
    payload, code = m.save("bad name!")
    assert code == 400 and payload["ok"] is False
    payload, code = m.save("a/b")
    assert code == 400
    m.seen[5:8, 5:8] = True
    m.log_odds[5:8, 5:8] = -1.0
    m.log_odds[5, 5] = 2.0
    m.scans = 2
    m.trail = [(0.0, 0.0), (0.5, 0.0)]
    payload, code = m.clear()
    assert code == 200 and payload["ok"] is True
    st = m.state()
    assert st["scans"] == 0 and st["known_percent"] == 0.0 and st["trail"] == [] and st["saved_to"] is None
