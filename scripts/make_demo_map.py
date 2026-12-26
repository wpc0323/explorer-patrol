"""Generate the demo occupancy map (pgm + yaml) and an initial waypoints file."""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from patrol.config import DEFAULT_MAP_YAML, DEFAULT_WAYPOINTS_YAML, MAPS_DIR  # noqa: E402
from patrol.gridmap import make_demo_map  # noqa: E402
from patrol.waypoints import Waypoint, WaypointStore  # noqa: E402


def main() -> None:
    MAPS_DIR.mkdir(parents=True, exist_ok=True)
    omap = make_demo_map()
    omap.save(DEFAULT_MAP_YAML, image_name="demo_map.pgm")
    print(f"map saved: {DEFAULT_MAP_YAML} ({omap.width}x{omap.height}, res={omap.resolution})")

    if not DEFAULT_WAYPOINTS_YAML.exists():
        store = WaypointStore([
            Waypoint("W1", "北侧通道", 2.6, 2.8, "start"),
            Waypoint("W2", "东北角", 3.0, -1.0, "point"),
            Waypoint("W3", "东侧桌旁", 2.4, -3.2, "point"),
            Waypoint("W4", "西南房间", -2.4, -0.8, "point"),
            Waypoint("W5", "西北角", -2.4, 3.0, "point"),
        ])
        verdict = store.validate(omap)
        print("initial waypoints valid:", verdict["ok"], verdict["errors"])
        store.save(DEFAULT_WAYPOINTS_YAML)
        print(f"waypoints saved: {DEFAULT_WAYPOINTS_YAML}")


if __name__ == "__main__":
    main()
