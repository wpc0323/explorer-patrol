"""Manual mapping session (simulated 2D lidar + log-odds occupancy grid).

Inspired by the reference repo's manual mapping flow (teleop drive -> SLAM ->
save ROS ``map_server`` pgm+yaml), re-implemented inside this project so it needs
no ROS/Gazebo:

* during "建图模式" the operator drives the quadruped manually from the web page
  (or keyboard); the server integrates a 360-degree virtual lidar scan into a
  log-odds occupancy grid built from MuJoCo rays;
* dynamic obstacles are treated as transparent (as a SLAM front-end would filter
  moving people), static ``arena_*`` geoms become occupied cells, ray paths
  become free cells, never-seen cells stay unknown;
* the live grid is streamed to the web page as PNG and can be saved as
  ``maps/<name>.pgm + <name>.yaml`` which loads directly into the annotate /
  navigation flow (``run_server.py --map maps/<name>.yaml``).
"""
from __future__ import annotations

import base64
import math
import re
import threading
from typing import Dict, List, Optional, Tuple

import numpy as np

try:  # optional: the real-robot venv only needs numpy for the web/nav stack
    import mujoco
except Exception:  # pragma: no cover
    mujoco = None

from .arena import MAP_ORIGIN, MAP_RESOLUTION, MAP_SIZE
from .config import MAPS_DIR
from .gridmap import OccupancyMap, encode_png
from .map3d import Map3D, raycast_points
from .scene import STATIC_PREFIX

LIDAR_RANGE_M = 6.0
LIDAR_HEIGHT_M = 0.55        # virtual lidar on a pole above the trunk, no self hits
LIDAR_MIN_RANGE_M = 0.22
LIDAR_RAYS = 181             # 2-degree resolution over 360 degrees
HIT_LOGODDS = 0.85
FREE_LOGODDS = 0.35
MAX_LOGODDS = 4.0
OCC_THRESHOLD = 0.35
SCAN_PERIOD_S = 0.12         # ~8 Hz virtual lidar
SCAN3D_PERIOD_S = 0.35       # ~3 Hz 3D point-cloud scan while mapping
CLEAR_DISC_M = 0.38          # the robot's own footprint is swept free around each pose


class MappingSession:
    def __init__(self, origin: Tuple[float, float] = MAP_ORIGIN, size_m: float = MAP_SIZE,
                 resolution: float = MAP_RESOLUTION, out_dir=None):
        self.resolution = float(resolution)
        self.origin = (float(origin[0]), float(origin[1]))
        self.width = int(round(size_m / resolution))
        self.height = int(round(size_m / resolution))
        self.size_m = float(size_m)
        self.map3d = Map3D(origin=self.origin, size_m=self.size_m, resolution=self.resolution)
        self.scans3d = 0
        self.out_dir = out_dir if out_dir is not None else MAPS_DIR
        self.lock = threading.RLock()
        self.log_odds = np.zeros((self.height, self.width), dtype=np.float32)
        self.seen = np.zeros((self.height, self.width), dtype=bool)
        self.trail: List[Tuple[float, float]] = []
        self.scans = 0
        self.saved_to: Optional[str] = None
        self.last_scan_t = -1e9
        self._geomid = np.zeros(1, dtype=np.int32)
        self._angles = np.linspace(-math.pi, math.pi, LIDAR_RAYS, endpoint=False)
        # precompute cell offsets for ray marching
        self._steps = np.arange(LIDAR_MIN_RANGE_M, LIDAR_RANGE_M, self.resolution)

    # ------------------------------------------------------------ grid helpers
    def world_to_grid(self, x: float, y: float) -> Tuple[int, int]:
        col = int(math.floor((x - self.origin[0]) / self.resolution))
        row = self.height - 1 - int(math.floor((y - self.origin[1]) / self.resolution))
        return row, col

    def _in_bounds(self, r: int, c: int) -> bool:
        return 0 <= r < self.height and 0 <= c < self.width

    def _update_free(self, x: float, y: float) -> None:
        r, c = self.world_to_grid(x, y)
        if not self._in_bounds(r, c):
            return
        self.log_odds[r, c] = max(-MAX_LOGODDS, self.log_odds[r, c] - FREE_LOGODDS)
        self.seen[r, c] = True

    def _update_hit(self, x: float, y: float) -> None:
        r, c = self.world_to_grid(x, y)
        if not self._in_bounds(r, c):
            return
        self.log_odds[r, c] = min(MAX_LOGODDS, self.log_odds[r, c] + HIT_LOGODDS)
        self.seen[r, c] = True

    def _mark_disc_free(self, x: float, y: float, radius: float) -> None:
        """Cells covered by the robot footprint (below lidar min range) are free."""
        r0, c0 = self.world_to_grid(x, y)
        rc = int(math.ceil(radius / self.resolution)) + 1
        for r in range(max(0, r0 - rc), min(self.height, r0 + rc + 1)):
            wy = self.origin[1] + (self.height - 1 - r + 0.5) * self.resolution
            for c in range(max(0, c0 - rc), min(self.width, c0 + rc + 1)):
                wx = self.origin[0] + (c + 0.5) * self.resolution
                if (wx - x) ** 2 + (wy - y) ** 2 <= radius * radius:
                    self.log_odds[r, c] = max(-MAX_LOGODDS, self.log_odds[r, c] - FREE_LOGODDS)
                    self.seen[r, c] = True

    # ------------------------------------------------------------ scanning
    def scan(self, robot, model, data) -> bool:
        """Integrate one 360-degree virtual lidar frame at the current robot pose."""
        if mujoco is None:
            raise RuntimeError("MappingSession.scan 需要 MuJoCo 仿真环境；真机建图待接入真实深度/激光传感器")
        x, y, yaw = robot.pose()
        pnt0 = np.array([x, y, LIDAR_HEIGHT_M], dtype=np.float64)
        with self.lock:
            self._mark_disc_free(x, y, CLEAR_DISC_M)
            for rel in self._angles:
                ang = yaw + float(rel)
                vec = np.array([math.cos(ang), math.sin(ang), 0.0], dtype=np.float64)
                start = pnt0.copy()
                travelled = 0.0
                hit_dist: Optional[float] = None
                for _ in range(5):
                    self._geomid[0] = -1
                    dist = mujoco.mj_ray(model, data, start, vec, None, 1, -1, self._geomid)
                    gid = int(self._geomid[0])
                    if gid < 0 or dist < 0:
                        break
                    total = travelled + dist
                    if total > LIDAR_RANGE_M:
                        break
                    gname = model.geom(gid).name
                    if gname.startswith(STATIC_PREFIX):
                        hit_dist = total
                        break
                    # dynamic obstacle or robot body: transparent, continue past it
                    travelled = total + 0.03
                    if travelled >= LIDAR_RANGE_M:
                        break
                    start = pnt0 + vec * travelled
                end = hit_dist if hit_dist is not None else LIDAR_RANGE_M
                # free cells along the ray
                for s in self._steps:
                    if s >= end - 0.05:
                        break
                    self._update_free(pnt0[0] + vec[0] * s, pnt0[1] + vec[1] * s)
                if hit_dist is not None:
                    self._update_hit(pnt0[0] + vec[0] * hit_dist, pnt0[1] + vec[1] * hit_dist)
            self.scans += 1
            if not self.trail or math.hypot(x - self.trail[-1][0], y - self.trail[-1][1]) >= 0.10:
                self.trail.append((round(x, 3), round(y, 3)))
            self.last_scan_t = robot.sim_time
            return True

    def scan3d(self, robot, model, data, **kwargs) -> int:
        """Integrate one 3D lidar ring frame (simulation) into the 3D cloud/height map."""
        if mujoco is None:
            raise RuntimeError("MappingSession.scan3d 需要 MuJoCo 仿真环境")
        x, y, yaw = robot.pose()
        try:
            sensor_z = float(data.qpos[2]) + 0.18
        except Exception:
            sensor_z = LIDAR_HEIGHT_M
        pts = raycast_points(model, data, x, y, yaw, sensor_z=sensor_z, **kwargs)
        n = self.map3d.integrate(pts)
        with self.lock:
            self.scans3d += 1
        return n

    def sync_terrain_occupancy(self, max_slope_deg: float = 30.0, max_step_m: float = 0.16,
                               min_ceiling_m: float = 0.55) -> Dict:
        """Rebuild the 2D occupancy grid from the 3D terrain classification.

        Used in the 3D terrain scene instead of the horizontal 2D laser scan:
        flat floor / gentle ramp / stairs become free, walls / tall blocks / low
        overhangs become occupied, unobserved cells stay unknown.
        """
        ha = self.map3d.height_arrays(max_slope_deg=max_slope_deg, max_step_m=max_step_m,
                                      min_ceiling_m=min_ceiling_m)
        known = ha["known"]
        blocked = ha["class"] == 3
        with self.lock:
            self.seen = known.copy()
            self.log_odds = np.where(blocked, 2.0, -2.0).astype(np.float32)
            self.log_odds[~known] = 0.0
            self.scans = max(self.scans, self.scans3d)
        return {"known": int(known.sum()), "blocked": int(blocked.sum()),
                "free": int((known & ~blocked).sum())}

    def _update_vec(self, xs: np.ndarray, ys: np.ndarray, delta: float) -> None:
        """Vectorised log-odds update for many sample points (free: delta<0, hit: delta>0)."""
        if xs.size == 0:
            return
        cols = np.floor((xs - self.origin[0]) / self.resolution).astype(np.int64)
        rows = self.height - 1 - np.floor((ys - self.origin[1]) / self.resolution).astype(np.int64)
        inside = (rows >= 0) & (rows < self.height) & (cols >= 0) & (cols < self.width)
        rows = rows[inside]
        cols = cols[inside]
        if rows.size == 0:
            return
        flat = rows * self.width + cols
        uniq, counts = np.unique(flat, return_counts=True)
        ur = uniq // self.width
        uc = uniq % self.width
        self.log_odds[ur, uc] = np.clip(self.log_odds[ur, uc] + delta * counts, -MAX_LOGODDS, MAX_LOGODDS)
        self.seen[ur, uc] = True

    def integrate_scan(self, x: float, y: float, yaw: float, ranges, angle_min: float = -math.pi,
                       angle_increment: Optional[float] = None, range_max: float = LIDAR_RANGE_M,
                       add_trail: bool = True) -> None:
        """Integrate a real 2D range scan (one range per angle, NaN/<=0 = no return).

        Used by the real-robot pipeline (ROS2 lidar bridge -> /api/sensor/scan):
        free cells are carved along each ray, the endpoint becomes an occupied cell.
        """
        arr = np.asarray(ranges, dtype=np.float32)
        n = arr.size
        if n == 0:
            return
        if angle_increment is None:
            angle_increment = 2.0 * math.pi / n
        valid = np.isfinite(arr) & (arr > 0.08)
        with self.lock:
            self._mark_disc_free(x, y, CLEAR_DISC_M)
            if valid.any():
                idx = np.where(valid)[0]
                rr = np.minimum(arr[idx].astype(np.float64), float(range_max))
                ang = yaw + angle_min + idx * angle_increment
                ca, sa = np.cos(ang), np.sin(ang)
                max_r = float(rr.max())
                ds = np.arange(max(LIDAR_MIN_RANGE_M * 0.5, 0.10), max_r, self.resolution * 1.5)
                if ds.size:
                    mask = ds[None, :] < (rr[:, None] - 0.08)
                    dx = ca[:, None] * ds[None, :]
                    dy = sa[:, None] * ds[None, :]
                    self._update_vec(x + dx[mask], y + dy[mask], -FREE_LOGODDS)
                self._update_vec(x + ca * rr, y + sa * rr, HIT_LOGODDS)
            self.scans += 1
            if add_trail and (not self.trail or math.hypot(x - self.trail[-1][0], y - self.trail[-1][1]) >= 0.10):
                self.trail.append((round(x, 3), round(y, 3)))

    def record_pose(self, x: float, y: float) -> None:
        """Used only by tests to place a scan pose without stepping physics."""
        with self.lock:
            if not self.trail or math.hypot(x - self.trail[-1][0], y - self.trail[-1][1]) >= 0.10:
                self.trail.append((round(x, 3), round(y, 3)))

    # ------------------------------------------------------------ rendering / export
    def occupancy_arrays(self) -> Tuple[np.ndarray, np.ndarray]:
        with self.lock:
            occ = self.seen & (self.log_odds > OCC_THRESHOLD)
            unknown = ~self.seen
            return occ.copy(), unknown.copy()

    def to_png(self) -> bytes:
        occ, unknown = self.occupancy_arrays()
        img = np.full((self.height, self.width), 246, dtype=np.uint8)   # free
        img[unknown] = 200                                              # unknown
        img[occ] = 28                                                   # occupied
        return encode_png(img)

    def state(self) -> Dict:
        occ, unknown = self.occupancy_arrays()
        with self.lock:
            known = float(self.seen.mean()) if self.seen.size else 0.0
            free_area = float(((self.seen & ~occ).sum()) * self.resolution ** 2)
            trail = list(self.trail)
            scans = self.scans
            saved_to = self.saved_to
            total_len = sum(math.hypot(trail[i + 1][0] - trail[i][0], trail[i + 1][1] - trail[i][1])
                            for i in range(len(trail) - 1))
        return {
            "width": self.width, "height": self.height,
            "resolution": self.resolution, "origin": [self.origin[0], self.origin[1]],
            "known_fraction": round(known, 3),
            "known_percent": round(known * 100.0, 1),
            "free_area_m2": round(free_area, 2),
            "occupied_cells": int(occ.sum()),
            "scans": scans,
            "trail": [[p[0], p[1]] for p in trail],
            "trail_length_m": round(total_len, 2),
            "saved_to": saved_to,
            "scans3d": self.scans3d,
            "cloud3d": self.map3d.stats(),
            "map_b64": base64.b64encode(self.to_png()).decode("ascii"),
        }

    def save(self, name: str = "mapped_map") -> Tuple[Dict, int]:
        name = (name or "mapped_map").strip()
        if not re.fullmatch(r"[A-Za-z0-9_\-]{1,32}", name):
            return {"ok": False, "message": "地图名只能包含字母、数字、下划线、连字符（≤32）"}, 400
        occ, unknown = self.occupancy_arrays()
        with self.lock:
            if int(self.seen.sum()) == 0:
                return {"ok": False, "message": "地图还是空的，先在建图模式里移动机械狗扫一圈"}, 400
            out_yaml = self.out_dir / f"{name}.yaml"
            omap = OccupancyMap(occ=occ, unknown=unknown, resolution=self.resolution, origin=self.origin)
            omap.save(out_yaml, image_name=f"{name}.pgm")
            out_3d = self.out_dir / f"{name}.3d.npz"
            try:
                self.map3d.save(out_3d)
            except Exception:
                out_3d = None
            self.saved_to = str(out_yaml)
            msg = (f"已保存 {name}.pgm/.yaml（已知 {float(self.seen.mean()) * 100:.1f}%）；"
                   "地图已生效，标定/导航模式可直接使用")
        payload = {"ok": True, "message": msg, "saved_to": str(out_yaml), "name": name}
        if out_3d is not None:
            payload["saved_3d_to"] = str(out_3d)
        return payload, 200

    def clear(self) -> Tuple[Dict, int]:
        with self.lock:
            self.log_odds[:] = 0.0
            self.seen[:] = False
            self.trail = []
            self.scans = 0
            self.scans3d = 0
            self.map3d.clear()
            self.saved_to = None
            self.last_scan_t = -1e9
        return {"ok": True, "message": "已清空建图结果，重新开始扫描"}, 200
