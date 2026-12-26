import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from patrol.gridmap import make_demo_map  # noqa: E402
from patrol.waypoints import WaypointStore  # noqa: E402


@pytest.fixture(scope="session")
def omap():
    return make_demo_map()


@pytest.fixture(scope="session")
def robot():
    """One shared MuJoCo robot for the whole test session (keeps memory footprint low)."""
    from patrol.robot import QuadrupedSim

    return QuadrupedSim()


@pytest.fixture()
def store(omap):
    return WaypointStore.load(ROOT / "maps" / "waypoints.yaml")
