"""3D point cloud + 2.5D height map (the foundation of the 3D upgrade).

The 2D occupancy grid stays the navigation map for flat scenes; this module adds
a parallel 3D representation so the web page can show a real point cloud and an
elevation/height map, annotation can store z/yaw, and later terrain-aware
planning can consume the height/slope data.

* Pure numpy on the server side (works in the real-robot venv without scipy).
* MuJoCo is only imported lazily inside :func:`raycast_points` (simulation).
* Stored as ``maps/<name>.3d.npz`` next to the usual ``.pgm/.yaml``.
"""
from __future__ import annotations

import base64
import math
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np

from .arena import MAP_ORIGIN, MAP_RESOLUTION, MAP_SIZE

Z_LO = -0.50            # lowest height stored in the 3D map (map frame, metres)
Z_HI = 3.00             # highest height stored
MAX_PAYLOAD_POINTS = 45000


def _b64(arr: np.ndarray) -> str:
    return base64.b64encode(np.ascontiguousarray(arr).tobytes()).decode("ascii")


class Map3D:
    def __init__(self, origin: Tuple[float, float] = MAP_ORIGIN, size_m: float = MAP_SIZE,
                 resolution: float = MAP_RESOLUTION, cloud_res: float = 0.08,
                 max_voxels: int = 80000):
        self.origin = (float(origin[0]), float(origin[1]))
        self.size_m = float(size_m)
        self.resolution = float(resolution)
        self.width = int(round(self.size_m / self.resolution))
        self.height = int(round(self.size_m / self.resolution))
        self.cloud_res = float(cloud_res)
        self.max_voxels = int(max_voxels)
        # per-cell height statistics (row 0 = north, same convention as OccupancyMap)
        self.z_min = np.full((self.height, self.width), np.inf, dtype=np.float32)
        self.z_max = np.full((self.height, self.width), -np.inf, dtype=np.float32)
        self.z_sum = np.zeros((self.height, self.width), dtype=np.float64)
        self.z_count = np.zeros((self.height, self.width), dtype=np.int32)
        # voxel-downsampled point cloud: key -> [x, y, z, n]
        self._vox: Dict[int, List[float]] = {}
        self._nx = int(math.ceil((self.size_m + 0.5) / self.cloud_res)) + 1
        self._ny = int(math.ceil((self.size_m + 0.5) / self.cloud_res)) + 1
        self._nz = int(math.ceil((Z_HI - Z_LO) / self.cloud_res)) + 1

    # ------------------------------------------------------------ update
    def clear(self) -> None:
        self.z_min.fill(np.inf)
        self.z_max.fill(-np.inf)
        self.z_sum.fill(0.0)
        self.z_count.fill(0)
        self._vox.clear()

    def integrate(self, points) -> int:
        """Accumulate world-frame points (N x 3, metres) into height map + point cloud."""
        pts = np.asarray(points, dtype=np.float64)
        if pts.ndim != 2 or pts.shape[0] == 0:
            return 0
        if pts.shape[1] >= 3:
            pts = pts[:, :3]
        pts = pts[np.isfinite(pts).all(axis=1)]
        if pts.shape[0] == 0:
            return 0
        x, y, z = pts[:, 0], pts[:, 1], pts[:, 2]
        ok = (z > Z_LO) & (z < Z_HI)
        cols = np.floor((x - self.origin[0]) / self.resolution).astype(np.int64)
        rows = self.height - 1 - np.floor((y - self.origin[1]) / self.resolution).astype(np.int64)
        ok &= (rows >= 0) & (rows < self.height) & (cols >= 0) & (cols < self.width)
        if not ok.any():
            return 0
        x, y, z = x[ok], y[ok], z[ok]
        rows, cols = rows[ok], cols[ok]
        np.minimum.at(self.z_min, (rows, cols), z.astype(np.float32))
        np.maximum.at(self.z_max, (rows, cols), z.astype(np.float32))
        np.add.at(self.z_sum, (rows, cols), z)
        np.add.at(self.z_count, (rows, cols), 1)

        # voxel downsample of the full 3D cloud
        ix = np.floor((x - (self.origin[0] - 0.25)) / self.cloud_res).astype(np.int64)
        iy = np.floor((y - (self.origin[1] - 0.25)) / self.cloud_res).astype(np.int64)
        iz = np.floor((z - Z_LO) / self.cloud_res).astype(np.int64)
        vok = (ix >= 0) & (ix < self._nx) & (iy >= 0) & (iy < self._ny) & (iz >= 0) & (iz < self._nz)
        if not vok.any():
            return 0
        ix, iy, iz = ix[vok], iy[vok], iz[vok]
        vx, vy, vz = x[vok], y[vok], z[vok]
        keys = (ix * self._ny + iy) * self._nz + iz
        uniq, inv = np.unique(keys, return_inverse=True)
        cnt = np.bincount(inv).astype(np.float64)
        sx = np.bincount(inv, weights=vx)
        sy = np.bincount(inv, weights=vy)
        sz = np.bincount(inv, weights=vz)
        vox = self._vox
        for k, n, ax, ay, az in zip(uniq.tolist(), cnt.tolist(), sx.tolist(), sy.tolist(), sz.tolist()):
            cur = vox.get(k)
            if cur is None:
                if len(vox) < self.max_voxels:
                    vox[k] = [ax / n, ay / n, az / n, n]
            else:
                tot = cur[3] + n
                cur[0] = (cur[0] * cur[3] + ax) / tot
                cur[1] = (cur[1] * cur[3] + ay) / tot
                cur[2] = (cur[2] * cur[3] + az) / tot
                cur[3] = tot
        return int(ok.sum())

    # ------------------------------------------------------------ queries
    def ground_z_at(self, x: float, y: float, default: float = 0.0) -> float:
        col = int(math.floor((x - self.origin[0]) / self.resolution))
        row = self.height - 1 - int(math.floor((y - self.origin[1]) / self.resolution))
        if 0 <= row < self.height and 0 <= col < self.width:
            if self.z_count[row, col] > 0 and np.isfinite(self.z_min[row, col]):
                return float(self.z_min[row, col])
        return float(default)

    def cloud_array(self) -> np.ndarray:
        if not self._vox:
            return np.zeros((0, 3), dtype=np.float32)
        arr = np.asarray([(v[0], v[1], v[2]) for v in self._vox.values()], dtype=np.float32)
        if arr.shape[0] > MAX_PAYLOAD_POINTS:
            idx = np.linspace(0, arr.shape[0] - 1, MAX_PAYLOAD_POINTS).astype(np.int64)
            arr = arr[idx]
        return arr

    def height_arrays(self, max_slope_deg: float = 30.0, max_step_m: float = 0.16,
                      min_ceiling_m: float = 0.55) -> Dict[str, np.ndarray]:
        """Compute height / slope / ceiling / terrain class grids.

        classes: 0 unknown, 1 flat, 2 ramp, 3 obstacle/blocked, 4 stairs (steep local
        slope but small step height and enough free height).  ``min_ceiling_m`` checks
        the free height above the local ground (arch tunnels are passable, low bars and
        wall faces are not).
        """
        known = self.z_count > 0
        z = np.where(known, self.z_min, np.nan).astype(np.float32)
        zmax = np.where(known, self.z_max, np.nan).astype(np.float32)
        zmean = np.where(known, self.z_sum / np.maximum(self.z_count, 1), np.nan).astype(np.float32)
        zf = np.where(known, z, 0.0).astype(np.float32)
        gy, gx = np.gradient(zf, self.resolution)
        slope = np.degrees(np.arctan(np.hypot(gx, gy))).astype(np.float32)
        slope = np.where(known, slope, 0.0)
        # largest height step to the 4-neighbours (captures walls / boxes / stair risers)
        step = np.zeros_like(zf)
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nb = np.roll(zf, (dr, dc), axis=(0, 1))
            nbk = np.roll(known, (dr, dc), axis=(0, 1))
            step = np.maximum(step, np.where(known & nbk, np.abs(zf - nb), 0.0))
        # lowest point above local ground+0.22 m -> ceiling (overhangs like the arch lintel)
        ceil = np.full((self.height, self.width), np.inf, dtype=np.float32)
        if self._vox:
            arr = np.asarray([(v[0], v[1], v[2]) for v in self._vox.values()], dtype=np.float32)
            cols = np.floor((arr[:, 0] - self.origin[0]) / self.resolution).astype(np.int64)
            rows = self.height - 1 - np.floor((arr[:, 1] - self.origin[1]) / self.resolution).astype(np.int64)
            ok = (rows >= 0) & (rows < self.height) & (cols >= 0) & (cols < self.width)
            r_ok, c_ok = rows[ok], cols[ok]
            zg = self.z_min[r_ok, c_ok]
            above = arr[ok, 2] > zg + 0.22
            if above.any():
                np.minimum.at(ceil, (r_ok[above], c_ok[above]), arr[ok, 2][above])
        ceiling = np.where(np.isfinite(ceil), ceil, np.nan).astype(np.float32)
        clear = ceiling - z
        low_ceiling = np.isfinite(clear) & (clear < min_ceiling_m)
        blocked = known & ((step > max_step_m) | low_ceiling)
        # steep cells are only allowed as "stairs": locally steep (riser / step edge) but
        # with small step height AND adjacent to flat tread cells.  A steep ramp has no
        # flat support around it and is therefore blocked instead of being mistaken for stairs.
        flat_base = known & (slope <= 8.0)
        flat_support = np.zeros((self.height, self.width), dtype=np.int16)
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                if dr == 0 and dc == 0:
                    continue
                flat_support += np.roll(flat_base, (dr, dc), axis=(0, 1)).astype(np.int16)
        steep_unsupported = known & ~blocked & (slope > max_slope_deg) & (flat_support < 2)
        blocked = blocked | steep_unsupported
        cls = np.zeros((self.height, self.width), dtype=np.uint8)
        cls[known & ~blocked] = 1
        cls[known & ~blocked & (slope > 8.0) & (slope <= max_slope_deg)] = 2
        cls[known & ~blocked & (slope > max_slope_deg)] = 4   # stairs: steep edge + flat tread nearby
        cls[blocked] = 3
        return {"z_min": z, "z_mean": zmean, "z_max": zmax, "slope": slope,
                "ceiling": ceiling, "ceiling_clear": clear.astype(np.float32),
                "step": step, "class": cls, "known": known, "blocked": blocked}

    def to_occupancy(self, max_slope_deg: float = 30.0, max_step_m: float = 0.16,
                     min_ceiling_m: float = 0.55):
        """Build an OccupancyMap from the 2.5D height/terrain classification.

        free = known & passable (flat / ramp / stairs with enough clearance),
        occupied = terrain obstacles (walls, tall blocks, low overhangs, steep steps),
        unknown = cells without 3D data.  Existing 2D A* / inflation / snapping then
        work on the terrain-aware grid and produce a path that respects slope/step/ceiling.
        """
        from .gridmap import OccupancyMap

        ha = self.height_arrays(max_slope_deg=max_slope_deg, max_step_m=max_step_m,
                                min_ceiling_m=min_ceiling_m)
        known = ha["known"]
        occ = ha["class"] == 3
        return OccupancyMap(occ=occ, unknown=~known, resolution=self.resolution, origin=self.origin)

    def stats(self) -> Dict:
        known = self.z_count > 0
        n_known = int(known.sum())
        arr = self.cloud_array()
        zs = self.z_min[known]
        zs_hi = self.z_max[known]
        cls = self.height_arrays()["class"]
        return {
            "points": len(self._vox),
            "known_cells": n_known,
            "known_percent": round(100.0 * n_known / max(1, known.size), 1),
            "z_min": round(float(zs.min()), 3) if zs.size else None,
            "z_max": round(float(zs_hi.max()), 3) if zs_hi.size else None,
            "cloud_payload_points": int(arr.shape[0]),
            "terrain_counts": {str(int(k)): int((cls == k).sum()) for k in (1, 2, 3, 4)},
        }

    def payload(self, map_version: int = 1, map_name: Optional[str] = None) -> Dict:
        arr = self.cloud_array()
        ha = self.height_arrays()
        z_payload = np.where(np.isfinite(ha["z_min"]), ha["z_min"], np.nan).astype(np.float32)
        clear_payload = np.where(np.isfinite(ha["ceiling_clear"]), ha["ceiling_clear"], 99.0).astype(np.float32)
        return {
            "width": self.width, "height": self.height,
            "resolution": self.resolution,
            "origin": [self.origin[0], self.origin[1]],
            "bounds": [self.origin[0], self.origin[1], self.size_m, self.size_m],
            "cloud_b64": _b64(arr),
            "cloud_count": int(arr.shape[0]),
            "height_b64": _b64(z_payload),
            "slope_b64": _b64(ha["slope"]),
            "class_b64": _b64(ha["class"]),
            "clearance_b64": _b64(clear_payload),
            "stats": self.stats(),
            "map_version": map_version,
            "map_name": map_name,
        }

    # ------------------------------------------------------------ persistence
    def save(self, path: str | Path) -> Path:
        out = Path(path)
        out.parent.mkdir(parents=True, exist_ok=True)
        arr = self.cloud_array()
        np.savez_compressed(
            out,
            origin=np.asarray(self.origin, dtype=np.float64),
            size_m=np.float64(self.size_m),
            resolution=np.float64(self.resolution),
            cloud_res=np.float64(self.cloud_res),
            z_min=np.where(np.isfinite(self.z_min), self.z_min, np.nan).astype(np.float32),
            z_max=np.where(np.isfinite(self.z_max), self.z_max, np.nan).astype(np.float32),
            z_sum=self.z_sum, z_count=self.z_count,
            cloud=arr.astype(np.float32),
        )
        return out

    @classmethod
    def load(cls, path: str | Path, origin=None, resolution=None, size_m=None) -> "Map3D":
        data = np.load(Path(path), allow_pickle=False)
        ox, oy = data["origin"].tolist()
        res = float(data["resolution"])
        sz = float(data["size_m"])
        obj = cls((ox, oy), sz, res, cloud_res=float(data.get("cloud_res", 0.08)))
        obj.z_min = data["z_min"].astype(np.float32).copy()
        obj.z_max = data["z_max"].astype(np.float32).copy()
        obj.z_sum = data["z_sum"].astype(np.float64).copy()
        obj.z_count = data["z_count"].astype(np.int32).copy()
        cloud = data["cloud"].astype(np.float32)
        for p in cloud:
            x, y, z = float(p[0]), float(p[1]), float(p[2])
            ix = int(math.floor((x - (obj.origin[0] - 0.25)) / obj.cloud_res))
            iy = int(math.floor((y - (obj.origin[1] - 0.25)) / obj.cloud_res))
            iz = int(math.floor((z - Z_LO) / obj.cloud_res))
            if 0 <= ix < obj._nx and 0 <= iy < obj._ny and 0 <= iz < obj._nz:
                key = (ix * obj._ny + iy) * obj._nz + iz
                obj._vox[key] = [x, y, z, 1]
        return obj


# ---------------------------------------------------------------- simulation raycast
def raycast_points(model, data, x: float, y: float, yaw: float, sensor_z: float = 0.55,
                   range_max: float = 6.0, n_az: int = 60, n_rings: int = 10,
                   elev_min_deg: float = -25.0, elev_max_deg: float = 25.0,
                   ground_fill: bool = False, gf_az: int = 48, gf_step: float = 0.22,
                   gf_range: float = 5.5, gf_target_z: float = 0.0) -> np.ndarray:
    """Cast a 3D ring of rays in a MuJoCo scene; return static/floor hit points (N x 3).

    Dynamic obstacles (``dyn_*``) and the robot's own geoms are treated as transparent
    (the ray continues until it reaches the floor or an ``arena_*`` static geom).
    ``ground_fill=True`` adds rays aimed at a dense grid of floor points around the
    sensor so the height map gets continuous ground/ramp/stairs coverage (the sparse
    elevation rings alone leave speckled unknown cells on the floor).
    """
    import mujoco

    geomid = np.zeros(1, dtype=np.int32)
    p0 = np.array([x, y, sensor_z], dtype=np.float64)
    out: List[Tuple[float, float, float]] = []

    def cast(vec: np.ndarray) -> None:
        start = p0.copy()
        travelled = 0.0
        for _ in range(7):
            geomid[0] = -1
            dist = mujoco.mj_ray(model, data, start, vec, None, 1, -1, geomid)
            gid = int(geomid[0])
            if gid < 0 or dist < 0:
                break
            total = travelled + dist
            if total > range_max:
                break
            gname = model.geom(gid).name
            if gname == "geom_floor" or gname.startswith("arena_"):
                out.append((float(p0[0] + vec[0] * total),
                            float(p0[1] + vec[1] * total),
                            float(p0[2] + vec[2] * total)))
                break
            # dynamic obstacle / robot self: transparent, keep going
            travelled = total + 0.03
            if travelled >= range_max:
                break
            start = p0 + vec * travelled

    az = np.linspace(-math.pi, math.pi, int(n_az), endpoint=False)
    els = np.radians(np.linspace(elev_min_deg, elev_max_deg, int(n_rings)))
    for el in els:
        ce, se = math.cos(el), math.sin(el)
        for a in az:
            ang = yaw + float(a)
            cast(np.array([ce * math.cos(ang), ce * math.sin(ang), se], dtype=np.float64))
    if ground_fill:
        gf_angles = np.linspace(-math.pi, math.pi, int(gf_az), endpoint=False)
        radii = np.arange(0.65, float(gf_range) + 1e-6, float(gf_step))
        for r in radii:
            for a in gf_angles:
                ang = yaw + float(a)
                # aim at a point on the local ground plane (default world floor z=0);
                # ramp/stairs surfaces above it are hit first along the way
                tx = x + math.cos(ang) * float(r)
                ty = y + math.sin(ang) * float(r)
                vec = np.array([tx - x, ty - y, float(gf_target_z) - sensor_z], dtype=np.float64)
                vec /= np.linalg.norm(vec)
                cast(vec)
    if not out:
        return np.zeros((0, 3), dtype=np.float32)
    return np.asarray(out, dtype=np.float32)


def bake_scene_points(model, data, poses=None, **kwargs) -> np.ndarray:
    """Bake a static 3D point cloud of the scene from several virtual sensor poses."""
    if poses is None:
        poses = [(-2.8, -2.8, 0.0), (0.0, -2.8, 0.0), (2.8, -2.8, 0.0),
                 (-2.8, 0.0, 0.0), (0.0, 0.0, 0.0), (2.8, 0.0, 0.0),
                 (-2.8, 2.8, 0.0), (0.0, 2.8, 0.0), (2.8, 2.8, 0.0)]
    chunks = [raycast_points(model, data, px, py, yaw, **kwargs) for px, py, yaw in poses]
    chunks = [c for c in chunks if c.shape[0]]
    if not chunks:
        return np.zeros((0, 3), dtype=np.float32)
    return np.vstack(chunks)
