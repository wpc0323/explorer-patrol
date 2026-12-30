"""Real-sensor helpers for our own mapping / perception (no official SLAM/nav).

Data path on the robot:
  ROS2 lidar driver (/livox_Lidar_node/xyz/pointcloud, PointCloud2)
    -> scripts/real_sensor_bridge.py  (system python3 + rclpy)
    -> 360-bin 2D scan in base_link XY
    -> POST /api/sensor/scan
    -> MappingSession.integrate_scan()      (our occupancy grid)
    -> ScanPerception.update()              (our dynamic-obstacle red dots)

Only pure numpy is needed here so the real-robot venv works without scipy/mujoco.
"""
from __future__ import annotations

import math
from typing import TYPE_CHECKING, Dict, List, Optional, Tuple

import numpy as np

if TYPE_CHECKING:  # avoid importing scipy/yaml in the lightweight ROS2 bridge process
    from .gridmap import OccupancyMap

# Static TF base_link -> laser_link (from robot systemd static_transform_publisher)
LASER_TF = {
    "x": 0.08418, "y": 0.0005, "z": 0.17608,
    "roll": -0.34906585, "pitch": 0.0, "yaw": -1.57079633,
}
# base_link -> base_footprint is z = -0.40, so ground is at base_link z = -0.40
BASE_LINK_GROUND_Z = -0.40


def _rot_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Extrinsic XYZ rotation: R = Rz(yaw) @ Ry(pitch) @ Rx(roll)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return rz @ ry @ rx


def lidar_points_to_base(points_laser: np.ndarray, mount: dict = None) -> np.ndarray:
    """Transform laser-frame points into the robot base_link frame (static mount TF)."""
    mount = mount or LASER_TF
    pts = np.asarray(points_laser, dtype=np.float64)
    if pts.size == 0:
        return np.zeros((0, 3), dtype=np.float64)
    pts = pts[np.isfinite(pts).all(axis=1)]
    if pts.shape[0] == 0:
        return np.zeros((0, 3), dtype=np.float64)
    rot = _rot_matrix(mount["roll"], mount["pitch"], mount["yaw"])
    trans = np.array([mount["x"], mount["y"], mount["z"]], dtype=np.float64)
    return pts @ rot.T + trans


def base_points_to_scan(base: np.ndarray, n_bins: int = 360, range_max: float = 8.0,
                        min_height: float = 0.20, max_height: float = 1.4,
                        min_range: float = 0.15,
                        ground_z: float = BASE_LINK_GROUND_Z) -> np.ndarray:
    """Project base_link 3D points into a 360-bin 2D range scan in the XY plane.

    Points are height-filtered (0.20~1.4 m above ground: keeps walls/furniture/people
    and rejects floor returns) and the minimum range per 1-degree bin is kept.
    Returns float32 array of length n_bins with NaN for bins without a return.
    """
    base = np.asarray(base, dtype=np.float64)
    if base.size == 0:
        return np.full(n_bins, np.nan, dtype=np.float32)
    height = base[:, 2] - ground_z
    keep = (height >= min_height) & (height <= max_height)
    if not keep.any():
        return np.full(n_bins, np.nan, dtype=np.float32)
    xy = base[keep, :2]
    rng = np.hypot(xy[:, 0], xy[:, 1])
    ang = np.arctan2(xy[:, 1], xy[:, 0])
    ok = (rng >= min_range) & (rng <= range_max)
    if not ok.any():
        return np.full(n_bins, np.nan, dtype=np.float32)
    ang = ang[ok]
    rng = rng[ok]
    idx = np.floor((ang + math.pi) / (2.0 * math.pi) * n_bins).astype(np.int64) % n_bins
    out = np.full(n_bins, np.inf, dtype=np.float32)
    np.minimum.at(out, idx, rng.astype(np.float32))
    out[np.isinf(out)] = np.nan
    return out


def lidar_points_to_scan(points_laser: np.ndarray, mount: dict = None, n_bins: int = 360,
                         range_max: float = 8.0, min_height: float = 0.20,
                         max_height: float = 1.4, min_range: float = 0.15,
                         ground_z: float = BASE_LINK_GROUND_Z) -> np.ndarray:
    """Laser-frame 3D points -> base_link -> 360-bin 2D range scan (see helpers above)."""
    base = lidar_points_to_base(points_laser, mount)
    return base_points_to_scan(base, n_bins=n_bins, range_max=range_max,
                               min_height=min_height, max_height=max_height,
                               min_range=min_range, ground_z=ground_z)


def voxel_downsample(points: np.ndarray, voxel: float = 0.08,
                     max_points: int = 6000) -> np.ndarray:
    """Voxel-grid downsample of a 3D point array (N x 3) using per-voxel centroids."""
    pts = np.asarray(points, dtype=np.float64)
    if pts.ndim != 2 or pts.shape[0] == 0:
        return np.zeros((0, 3), dtype=np.float32)
    pts = pts[:, :3]
    pts = pts[np.isfinite(pts).all(axis=1)]
    if pts.shape[0] == 0:
        return np.zeros((0, 3), dtype=np.float32)
    q = np.floor(pts / max(float(voxel), 1e-3)).astype(np.int64)
    q = q - q.min(axis=0)
    dims = q.max(axis=0) + 1
    flat = (q[:, 0] * int(dims[1]) + q[:, 1]) * int(dims[2]) + q[:, 2]
    _, inv = np.unique(flat, return_inverse=True)
    cnt = np.bincount(inv).astype(np.float64)
    cx = np.bincount(inv, weights=pts[:, 0]) / cnt
    cy = np.bincount(inv, weights=pts[:, 1]) / cnt
    cz = np.bincount(inv, weights=pts[:, 2]) / cnt
    out = np.column_stack([cx, cy, cz]).astype(np.float32)
    if out.shape[0] > int(max_points):
        idx = np.linspace(0, out.shape[0] - 1, int(max_points)).astype(np.int64)
        out = out[idx]
    return out


def base_points_to_cloud(base: np.ndarray, range_max: float = 6.0,
                         min_height: float = -0.05, max_height: float = 1.6,
                         ground_z: float = BASE_LINK_GROUND_Z, voxel: float = 0.08,
                         max_points: int = 6000) -> np.ndarray:
    """Base_link 3D points -> filtered & voxel-downsampled 3D cloud for /api/sensor/cloud.

    Uses a wider height band than the 2D scan (includes the floor, ~ -0.05 m above
    ground, so the 3D height map has ground/terrain points) and voxel-downsamples
    to keep the HTTP payload small.
    """
    base = np.asarray(base, dtype=np.float64)
    if base.ndim != 2 or base.shape[0] == 0:
        return np.zeros((0, 3), dtype=np.float32)
    height = base[:, 2] - ground_z
    rng = np.hypot(base[:, 0], base[:, 1])
    keep = (height >= min_height) & (height <= max_height) & (rng >= 0.10) & (rng <= range_max)
    if not keep.any():
        return np.zeros((0, 3), dtype=np.float32)
    return voxel_downsample(base[keep], voxel=voxel, max_points=max_points)


class ScanTrack:
    __slots__ = ("id", "x", "y", "last_seen", "first_seen", "hits")

    def __init__(self, tid: int, x: float, y: float, t: float):
        self.id = tid
        self.x = x
        self.y = y
        self.last_seen = t
        self.first_seen = t
        self.hits = 1


class ScanPerception:
    """Dynamic obstacles from 2D scans + our static map (own implementation).

    A scan endpoint becomes a red-dot candidate only if it lies well inside the
    mapped known-free area (not near unknown cells), is farther than
    ``map_tol_m`` from every occupied map cell (tolerant to mapping noise), and
    belongs to a cluster with at least ``min_cluster_points`` bins. Candidates
    are clustered and tracked; a track is reported only after ``min_hits``
    consecutive scans (one-frame noise/reflections never show up), keeps a
    compact display id 1..N, and disappears after ``memory_s`` without hits.
    """

    def __init__(self, omap: "OccupancyMap", memory_s: float = 0.8,
                 map_tol_m: float = 0.35, cluster_gap_m: float = 0.45,
                 match_dist_m: float = 0.7, max_range_m: float = 6.0,
                 min_range_m: float = 0.25, min_cluster_points: int = 2,
                 min_hits: int = 3, free_margin_m: float = 0.15):
        self.omap = omap
        self.memory_s = float(memory_s)
        self.map_tol_m = float(map_tol_m)
        self.cluster_gap_m = float(cluster_gap_m)
        self.match_dist_m = float(match_dist_m)
        self.max_range_m = float(max_range_m)
        self.min_range_m = float(min_range_m)
        self.min_cluster_points = int(min_cluster_points)
        self.min_hits = int(min_hits)
        self.free_margin_m = float(free_margin_m)
        self.tracks: Dict[int, ScanTrack] = {}
        self._next_id = 1
        # known-free cells of the active map: red dots may only live on top of an
        # existing map (unknown/unexplored area is NOT a "non-map object").
        # Erode the free space by free_margin_m so endpoints at the frontier
        # between mapped and unknown areas are ignored as well.
        free = (~omap.occ) & (~omap.unknown)
        k = int(math.ceil(self.free_margin_m / omap.resolution)) if self.free_margin_m > 0 else 0
        inner = free.copy()
        h, w = free.shape
        for dr in range(-k, k + 1):
            for dc in range(-k, k + 1):
                if dr == 0 and dc == 0:
                    continue
                inner[max(0, dr):h + min(0, dr), max(0, dc):w + min(0, dc)] &= \
                    free[max(0, -dr):h + min(0, -dr), max(0, -dc):w + min(0, -dc)]
        self._free_mask = inner
        # precompute occupied cell centres once
        occ_rc = np.argwhere(omap.occ)
        self._occ_xy = np.empty((0, 2), dtype=np.float64)
        if occ_rc.size:
            rows = occ_rc[:, 0].astype(np.float64)
            cols = occ_rc[:, 1].astype(np.float64)
            self._occ_xy = np.column_stack([
                omap.origin[0] + (cols + 0.5) * omap.resolution,
                omap.origin[1] + (omap.height - 1 - rows + 0.5) * omap.resolution,
            ])

    def reset(self) -> None:
        self.tracks.clear()
        self._next_id = 1

    def _near_occupied(self, pts: np.ndarray) -> np.ndarray:
        """Boolean mask: point lies within map_tol_m of any occupied map cell."""
        if self._occ_xy.size == 0 or pts.shape[0] == 0:
            return np.zeros(pts.shape[0], dtype=bool)
        # grid-bucket the occupied cells for speed (map_tol ~ 0.22 m)
        tol2 = self.map_tol_m ** 2
        out = np.zeros(pts.shape[0], dtype=bool)
        cell = self.omap.resolution
        occ_r = np.floor((self._occ_xy[:, 0] - self.omap.origin[0]) / cell).astype(np.int64)
        occ_c = np.floor((self._occ_xy[:, 1] - self.omap.origin[1]) / cell).astype(np.int64)
        buckets: Dict[Tuple[int, int], List[int]] = {}
        for i in range(self._occ_xy.shape[0]):
            buckets.setdefault((int(occ_r[i]), int(occ_c[i])), []).append(i)
        span = int(math.ceil(self.map_tol_m / cell)) + 1
        for j in range(pts.shape[0]):
            pr = int(math.floor((pts[j, 0] - self.omap.origin[0]) / cell))
            pc = int(math.floor((pts[j, 1] - self.omap.origin[1]) / cell))
            best = tol2 + 1.0
            for dr in range(-span, span + 1):
                for dc in range(-span, span + 1):
                    idxs = buckets.get((pr + dr, pc + dc))
                    if not idxs:
                        continue
                    d2 = ((self._occ_xy[idxs, 0] - pts[j, 0]) ** 2 +
                          (self._occ_xy[idxs, 1] - pts[j, 1]) ** 2).min()
                    if d2 < best:
                        best = d2
            out[j] = best <= tol2
        return out

    @staticmethod
    def _cluster(points: np.ndarray, gap: float) -> List[np.ndarray]:
        n = points.shape[0]
        if n == 0:
            return []
        visited = np.zeros(n, dtype=bool)
        clusters: List[np.ndarray] = []
        gap2 = gap * gap
        for i in range(n):
            if visited[i]:
                continue
            stack = [i]
            visited[i] = True
            members = [i]
            while stack:
                k = stack.pop()
                d2 = ((points - points[k]) ** 2).sum(axis=1)
                nbrs = np.where((~visited) & (d2 <= gap2))[0]
                for nb in nbrs:
                    visited[nb] = True
                    stack.append(int(nb))
                    members.append(int(nb))
            clusters.append(points[members])
        return clusters

    def update(self, pose: Tuple[float, float, float], ranges, angle_min: float = -math.pi,
               angle_increment: Optional[float] = None, sim_time: float = 0.0,
               range_max: Optional[float] = None) -> List[dict]:
        x, y, yaw = pose
        if not self._free_mask.any():
            # no map yet (blank unknown grid) -> nothing can be "not on the map"
            self.tracks.clear()
            return []
        arr = np.asarray(ranges, dtype=np.float32)
        n = arr.size
        if angle_increment is None:
            angle_increment = 2.0 * math.pi / max(1, n)
        rmax = float(range_max if range_max is not None else self.max_range_m)
        rmax = min(rmax, self.max_range_m)
        valid = np.isfinite(arr) & (arr >= self.min_range_m) & (arr <= rmax)
        estimates: List[Tuple[float, float]] = []
        if valid.any():
            idx = np.where(valid)[0]
            r = arr[idx].astype(np.float64)
            ang = yaw + angle_min + idx * angle_increment
            wx = x + np.cos(ang) * r
            wy = y + np.sin(ang) * r
            pts = np.column_stack([wx, wy])
            # only points inside KNOWN FREE cells of the active map can be red dots:
            # unknown / unexplored area is just not mapped yet, not a dynamic object
            b = self.omap
            cols = np.floor((pts[:, 0] - b.origin[0]) / b.resolution).astype(np.int64)
            rows = b.height - 1 - np.floor((pts[:, 1] - b.origin[1]) / b.resolution).astype(np.int64)
            inside = (rows >= 0) & (rows < b.height) & (cols >= 0) & (cols < b.width)
            pts = pts[inside]
            if pts.shape[0]:
                r_in = rows[inside]
                c_in = cols[inside]
                pts = pts[self._free_mask[r_in, c_in]]
            if pts.shape[0]:
                static = self._near_occupied(pts)
                cand = pts[~static]
                for cluster in self._cluster(cand, self.cluster_gap_m):
                    if cluster.shape[0] < self.min_cluster_points:
                        continue
                    estimates.append((float(cluster[:, 0].mean()), float(cluster[:, 1].mean())))

        # associate with existing tracks (nearest neighbour)
        used = set()
        for ex, ey in estimates:
            best_id, best_d = None, self.match_dist_m
            for tid, tr in self.tracks.items():
                if tid in used:
                    continue
                d = math.hypot(tr.x - ex, tr.y - ey)
                if d < best_d:
                    best_id, best_d = tid, d
            if best_id is None:
                tid = self._next_id
                self._next_id += 1
                self.tracks[tid] = ScanTrack(tid, ex, ey, sim_time)
                used.add(tid)
            else:
                tr = self.tracks[best_id]
                tr.x = 0.4 * tr.x + 0.6 * ex
                tr.y = 0.4 * tr.y + 0.6 * ey
                tr.last_seen = sim_time
                tr.hits += 1
                used.add(best_id)

        expired = [tid for tid, tr in self.tracks.items() if sim_time - tr.last_seen > self.memory_s]
        for tid in expired:
            del self.tracks[tid]

        out = []
        # only confirmed tracks (seen >= min_hits scans), display ids compact 1..N
        visible = [tid for tid in sorted(self.tracks) if self.tracks[tid].hits >= self.min_hits]
        for eid, tid in enumerate(visible, start=1):
            tr = self.tracks[tid]
            age = max(0.0, sim_time - tr.last_seen)
            out.append({"id": eid, "x": round(tr.x, 3), "y": round(tr.y, 3),
                        "age": round(age, 3), "fading": age > 0.12})
        return out
