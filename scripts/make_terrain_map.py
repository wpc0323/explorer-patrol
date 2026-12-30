"""Generate the 3D terrain demo map (ramp + stairs + arch) for the simulation.

Outputs:
  maps/demo_terrain.yaml / maps/demo_terrain.pgm  (2D traversability map from 2.5D terrain)
  maps/demo_terrain.3d.npz                        (3D point cloud + height map)

Run:  python scripts/make_terrain_map.py
"""
from __future__ import annotations

import sys
import time
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from patrol.arena import MAP_ORIGIN, MAP_RESOLUTION, MAP_SIZE, scene_layout  # noqa: E402
from patrol.config import ASSETS, MAPS_DIR  # noqa: E402
from patrol.map3d import Map3D, raycast_points  # noqa: E402
from patrol.scene import build_scene_xml  # noqa: E402

MAX_SLOPE_DEG = 30.0
MAX_STEP_M = 0.16
MIN_CEILING_M = 0.55


def _pose_height(x: float, y: float, boxes, margin: float = 0.15):
    """Return standing surface height at (x, y), or None if blocked by walls/posts/block."""
    base = 0.0
    for b in boxes:
        if b.z0 > 0.35:          # elevated lintels do not block standing underneath
            continue
        if (abs(x - b.cx) <= b.sx / 2 + margin) and (abs(y - b.cy) <= b.sy / 2 + margin):
            if b.name.startswith(("stair", "ramp")):
                base = max(base, b.z0 + b.height)
            else:
                return None
    return base


def main() -> int:
    boxes, dyn = scene_layout("terrain")
    out_xml = ASSETS / "runtime_terrain.xml"
    build_scene_xml(boxes=boxes, dynamic=dyn, out_path=out_xml)
    model = mujoco.MjModel.from_xml_path(str(out_xml))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    t0 = time.perf_counter()
    poses = []
    for gx in np.arange(-3.25, 3.26, 0.55):
        for gy in np.arange(-3.25, 3.26, 0.55):
            base = _pose_height(float(gx), float(gy), boxes)
            if base is not None:
                poses.append((float(gx), float(gy), 0.0, base))
    print(f"raycast poses: {len(poses)}")
    m3 = Map3D(origin=MAP_ORIGIN, size_m=MAP_SIZE, resolution=MAP_RESOLUTION)
    for px, py, yaw, base in poses:
        pts = raycast_points(model, data, px, py, yaw, sensor_z=base + 0.55, range_max=6.0,
                             n_az=48, n_rings=12, elev_min_deg=-40.0, elev_max_deg=18.0,
                             ground_fill=True, gf_az=72, gf_step=0.14, gf_range=4.9,
                             gf_target_z=base)
        m3.integrate(pts)
    st = m3.stats()
    print(f"3D map: {st['points']} voxels, {st['known_percent']}% height cells, "
          f"terrain={st['terrain_counts']} ({time.perf_counter() - t0:.2f} s)")

    omap = m3.to_occupancy(MAX_SLOPE_DEG, MAX_STEP_M, MIN_CEILING_M)
    free = (~omap.occ) & (~omap.unknown)
    print(f"2D terrain map: free={int(free.sum())} occ={int(omap.occ.sum())} "
          f"unknown={int(omap.unknown.sum())}")

    MAPS_DIR.mkdir(parents=True, exist_ok=True)
    omap.save(MAPS_DIR / "demo_terrain.yaml", image_name="demo_terrain.pgm")
    m3.save(MAPS_DIR / "demo_terrain.3d.npz")
    print("saved maps/demo_terrain.yaml/.pgm and maps/demo_terrain.3d.npz")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
