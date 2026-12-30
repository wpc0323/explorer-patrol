"""Demo arena layout: single source of truth for map generation and MuJoCo scene.

World frame: x right / east, y up / north, metres. Map covers [-4, 4] x [-4, 4].
"""
from dataclasses import dataclass, field
from typing import List, Tuple

MAP_SIZE = 8.0
MAP_ORIGIN = (-4.0, -4.0)
MAP_RESOLUTION = 0.05

ROBOT_START = (0.0, 0.0, 0.0)  # x, y, yaw(rad); yaw 0 faces +x


@dataclass
class Box:
    name: str
    cx: float
    cy: float
    sx: float
    sy: float
    height: float = 1.0
    z0: float = 0.0                          # base height (for lintels / elevated parts)
    euler: Tuple[float, float, float] = (0.0, 0.0, 0.0)  # degrees, for ramps

    @property
    def xmin(self):
        return self.cx - self.sx / 2

    @property
    def xmax(self):
        return self.cx + self.sx / 2

    @property
    def ymin(self):
        return self.cy - self.sy / 2

    @property
    def ymax(self):
        return self.cy + self.sy / 2


# Outer walls (thickness 0.2) + inner walls + pillars
STATIC_BOXES: List[Box] = [
    Box("wall_south", 0.0, -3.9, 8.0, 0.2),
    Box("wall_north", 0.0, 3.9, 8.0, 0.2),
    Box("wall_west", -3.9, 0.0, 0.2, 8.0),
    Box("wall_east", 3.9, 0.0, 0.2, 8.0),
    Box("wall_A", -1.4, -1.9, 0.2, 4.2),      # vertical divider, opening to the north
    Box("wall_B", -2.2, 2.0, 3.6, 0.2),       # horizontal divider, opening to the east
    Box("pillar_left", -2.6, -2.2, 0.8, 0.8),
    Box("pillar_center", 1.9, 0.8, 0.7, 0.7),
    Box("table_east", 2.6, -2.3, 0.9, 0.6, height=0.6),
]


@dataclass
class DynamicObstacle:
    name: str
    radius: float
    height: float
    # ping-pong between a and b at given speed (m/s), starting at a
    a: Tuple[float, float]
    b: Tuple[float, float]
    speed: float = 0.3
    phase: float = 0.0  # 0..1 fraction of the leg already travelled

    def position_at(self, t: float) -> Tuple[float, float]:
        ax, ay = self.a
        bx, by = self.b
        length = ((bx - ax) ** 2 + (by - ay) ** 2) ** 0.5
        period = 2.0 * length / max(self.speed, 1e-6)
        u = ((t / period) + self.phase) % 1.0
        s = 2.0 * u if u < 0.5 else 2.0 * (1.0 - u)
        return ax + (bx - ax) * s, ay + (by - ay) * s

    def velocity_at(self, t: float) -> Tuple[float, float]:
        eps = 1e-3
        x0, y0 = self.position_at(t - eps)
        x1, y1 = self.position_at(t + eps)
        return (x1 - x0) / (2 * eps), (y1 - y0) / (2 * eps)


DYNAMIC_OBSTACLES: List[DynamicObstacle] = [
    DynamicObstacle("walker_a", 0.18, 1.2, (0.9, -1.4), (0.9, 1.4), speed=0.35, phase=0.0),
    DynamicObstacle("walker_b", 0.18, 1.2, (0.6, 2.9), (3.1, 2.9), speed=0.30, phase=0.25),
]

# ---- 3D terrain demo layout (`--scene terrain`) --------------------------------
# Outer walls + an arch tunnel (passable underneath), a gentle ramp (~10 deg) and
# a 5-step staircase (0.11 m risers) + one tall block.  Used to demonstrate the
# 3D point cloud / height map / 2.5D traversal constraints and z-path planning.
TERRAIN_STATIC_BOXES: List[Box] = list(STATIC_BOXES[:4]) + [
    # arch tunnel at x ~ 1.75, passable along x through y in [-0.83, 0.83]
    Box("arch_post_s", 1.75, -0.95, 0.24, 0.24, height=1.20),
    Box("arch_post_n", 1.75, 0.95, 0.24, 0.24, height=1.20),
    Box("arch_lintel", 1.75, 0.0, 0.30, 2.14, height=0.22, z0=0.95),
    # gentle ramp (~10 deg, rises 0.35 m toward -x, y in [0.95, 2.30]) built as 14 thin
    # solid micro-steps (25 mm rise each) so it is a closed solid with no gap underneath
    *[Box(f"ramp_{i + 1:02d}", -0.67 - 0.14 * i, 1.62, 0.14, 1.35,
          height=0.025 * (i + 1)) for i in range(14)],
    # stairs: 5 steps, riser 0.11 m, tread 0.30 m, ascending toward -x, y in [-2.38, -1.02]
    Box("stair_1", -0.75, -1.70, 0.30, 1.35, height=0.11),
    Box("stair_2", -1.05, -1.70, 0.30, 1.35, height=0.22),
    Box("stair_3", -1.35, -1.70, 0.30, 1.35, height=0.33),
    Box("stair_4", -1.65, -1.70, 0.30, 1.35, height=0.44),
    Box("stair_5", -1.95, -1.70, 0.30, 1.35, height=0.55),
    # a tall block obstacle in the south-east corner
    Box("block_se", 2.70, -2.20, 0.80, 0.80, height=1.00),
]
TERRAIN_DYNAMIC_OBSTACLES: List[DynamicObstacle] = []


def scene_layout(name: str = "flat"):
    """Return (static boxes, dynamic obstacles) for a named scene preset."""
    name = (name or "flat").lower()
    if name == "terrain":
        return list(TERRAIN_STATIC_BOXES), list(TERRAIN_DYNAMIC_OBSTACLES)
    return list(STATIC_BOXES), list(DYNAMIC_OBSTACLES)

# Static occupied-ish map: anything not listed as free starts as unknown? For the
# demo map every cell is known (0 free / 100 occupied) so the web renders cleanly.
