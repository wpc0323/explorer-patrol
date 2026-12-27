"""Project paths and shared constants."""
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
ASSETS = ROOT / "assets" / "dobot_quad"
DOBOT_XML = ASSETS / "dobot_quad.xml"
DOBOT_YAML = ASSETS / "dobot.yaml"
POLICY_ONNX = ASSETS / "policy_1.onnx"
WEB_DIR = ROOT / "web"
MAPS_DIR = ROOT / "maps"

DEFAULT_MAP_YAML = MAPS_DIR / "demo_map.yaml"
DEFAULT_WAYPOINTS_YAML = MAPS_DIR / "waypoints.yaml"

# Robot / planning geometry (metres)
ROBOT_RADIUS = 0.15          # footprint radius of the quadruped (safety barrier half of old 0.30)
PATH_PADDING = 0.02          # extra clearance while searching paths (inflation margin)
SNAP_RADIUS = 0.12           # annotation click snap search radius (matches old annotate_waypoints.py)
TURN_THRESHOLD_DEG = 30.0    # turn >= threshold -> kind "turn", else "pass"
ARRIVE_RADIUS = 0.22
DEFAULT_SPEED = 0.30         # desired ground speed (m/s)
MAX_SPEED = 0.40

# Perception (simulated depth camera)
CAM_HFOV_DEG = 86.0
CAM_VFOV_DEG = 57.0
CAM_RANGE_M = 4.0
CAM_MOUNT_XYZ = (0.33, 0.0, 0.05)   # in trunk frame
CAM_N_RAYS = 81
OBSTACLE_MEMORY_S = 0.8      # red dot stays visible this long after last seen
OBSTACLE_RADIUS_EST = 0.18   # assumed obstacle radius (nearest return + radius = centre)

# Manual teleop while mapping
TELEOP_TIMEOUT_S = 0.6       # robot stops if no fresh teleop command arrives
