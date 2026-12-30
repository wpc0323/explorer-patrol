"""2D occupancy grid map: ROS map_server PGM/YAML I/O, clearance, A*, LOS shortcut."""
from __future__ import annotations

import heapq
import math
import struct
import zlib
from pathlib import Path
from typing import List, Optional, Sequence, Tuple

import numpy as np
import yaml

try:  # scipy is optional: the real-robot venv only guarantees numpy
    from scipy.ndimage import distance_transform_edt
except Exception:  # pragma: no cover - exercised by the fallback unit test
    distance_transform_edt = None

from .arena import DynamicObstacle, Box, MAP_ORIGIN, MAP_RESOLUTION, MAP_SIZE, STATIC_BOXES

Point = Tuple[float, float]


def _edt_fallback(blocked: np.ndarray) -> np.ndarray:
    """8-connected chamfer distance (in cells) to the nearest blocked cell (Dijkstra)."""
    h, w = blocked.shape
    dist = np.full((h, w), np.inf, dtype=np.float32)
    heap: list = []
    for r, c in np.argwhere(blocked):
        dist[r, c] = 0.0
        heap.append((0.0, int(r), int(c)))
    heapq.heapify(heap)
    diag = math.sqrt(2.0)
    neighbours = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
                  (-1, -1, diag), (-1, 1, diag), (1, -1, diag), (1, 1, diag)]
    while heap:
        d, r, c = heapq.heappop(heap)
        if d > dist[r, c] + 1e-6:
            continue
        for dr, dc, cost in neighbours:
            nr, nc = r + dr, c + dc
            if 0 <= nr < h and 0 <= nc < w:
                nd = d + cost
                if nd < dist[nr, nc] - 1e-6:
                    dist[nr, nc] = nd
                    heapq.heappush(heap, (nd, nr, nc))
    return dist


def make_demo_map(
    boxes: Sequence[Box] = STATIC_BOXES,
    size_m: float = MAP_SIZE,
    origin: Point = MAP_ORIGIN,
    resolution: float = MAP_RESOLUTION,
) -> "OccupancyMap":
    """Rasterise axis-aligned boxes into a fully-known grid (0 free / 100 occupied)."""
    w = h = int(round(size_m / resolution))
    occ = np.zeros((h, w), dtype=bool)
    cols = np.arange(w)
    rows = np.arange(h)
    xs = origin[0] + (cols + 0.5) * resolution
    ys = origin[1] + (h - 1 - rows + 0.5) * resolution
    for b in boxes:
        cmask = (xs >= b.xmin) & (xs <= b.xmax)
        rmask = (ys >= b.ymin) & (ys <= b.ymax)
        if cmask.any() and rmask.any():
            occ[np.ix_(rmask, cmask)] = True
    return OccupancyMap(occ=occ, unknown=np.zeros_like(occ), resolution=resolution, origin=origin)


class OccupancyMap:
    """Occupancy grid in image orientation: row 0 is north/top, col 0 is west/left."""

    def __init__(self, occ: np.ndarray, unknown: np.ndarray, resolution: float, origin: Point):
        self.occ = occ.astype(bool)
        self.unknown = unknown.astype(bool)
        self.resolution = float(resolution)
        self.origin = (float(origin[0]), float(origin[1]))
        self.height, self.width = occ.shape
        self._clearance = None

    # ---------------- I/O ----------------
    @classmethod
    def load(cls, yaml_path: str | Path) -> "OccupancyMap":
        yaml_path = Path(yaml_path)
        meta = yaml.safe_load(yaml_path.read_text(encoding="utf-8"))
        image_path = (yaml_path.parent / meta["image"]).resolve()
        pixels = read_pgm(image_path)
        res = float(meta["resolution"])
        origin = meta.get("origin", [0.0, 0.0, 0.0])
        negate = int(meta.get("negate", 0))
        occ_th = float(meta.get("occupied_thresh", 0.65))
        free_th = float(meta.get("free_thresh", 0.196))
        p = pixels.astype(np.float32) / 255.0
        probability = p if negate else (1.0 - p)
        occ = probability > occ_th
        unknown = probability <= occ_th
        unknown &= probability >= free_th
        return cls(occ=occ, unknown=unknown, resolution=res, origin=(origin[0], origin[1]))

    def save(self, yaml_path: str | Path, image_name: str = "demo_map.pgm") -> None:
        yaml_path = Path(yaml_path)
        yaml_path.parent.mkdir(parents=True, exist_ok=True)
        img = np.full((self.height, self.width), 254, dtype=np.uint8)
        img[self.unknown] = 205
        img[self.occ] = 0
        write_pgm(yaml_path.parent / image_name, img)
        meta = {
            "image": image_name,
            "mode": "trinary",
            "resolution": self.resolution,
            "origin": [self.origin[0], self.origin[1], 0.0],
            "negate": 0,
            "occupied_thresh": 0.65,
            "free_thresh": 0.196,
        }
        yaml_path.write_text(yaml.safe_dump(meta, sort_keys=False), encoding="utf-8")

    def to_png(self) -> bytes:
        """Render an 8-bit greyscale PNG for the web pages."""
        img = np.full((self.height, self.width), 245, dtype=np.uint8)
        img[self.unknown] = 170
        img[self.occ] = 45
        return encode_png(img)

    # ---------------- geometry ----------------
    def world_to_grid(self, x: float, y: float) -> Tuple[int, int]:
        """World (x, y) -> (row, col)."""
        col = int(math.floor((x - self.origin[0]) / self.resolution))
        row = self.height - 1 - int(math.floor((y - self.origin[1]) / self.resolution))
        return row, col

    def grid_to_world(self, row: int, col: int) -> Point:
        """Cell centre (row, col) -> world (x, y)."""
        x = self.origin[0] + (col + 0.5) * self.resolution
        y = self.origin[1] + (self.height - 1 - row + 0.5) * self.resolution
        return x, y

    def in_bounds(self, row: int, col: int) -> bool:
        return 0 <= row < self.height and 0 <= col < self.width

    @property
    def clearance(self) -> np.ndarray:
        """Distance (m) from each cell centre to the nearest occupied cell surface."""
        if self._clearance is None:
            blocked = self.occ | self.unknown
            if distance_transform_edt is not None:
                edt = distance_transform_edt(~blocked) * self.resolution
            else:
                edt = _edt_fallback(blocked).astype(np.float64) * self.resolution
            self._clearance = np.maximum(edt - 0.5 * self.resolution, 0.0)
        return self._clearance

    def free_mask(self, radius: float = 0.0, extra: float = 0.0) -> np.ndarray:
        return (~self.occ) & (~self.unknown) & (self.clearance >= radius + extra)

    def clearance_at(self, x: float, y: float) -> float:
        row, col = self.world_to_grid(x, y)
        if not self.in_bounds(row, col):
            return 0.0
        return float(self.clearance[row, col])

    def is_free(self, x: float, y: float, radius: float = 0.0, extra: float = 0.0) -> bool:
        row, col = self.world_to_grid(x, y)
        if not self.in_bounds(row, col):
            return False
        return bool(self.free_mask(radius, extra)[row, col])

    def _snap_with_mask(self, x: float, y: float, free: np.ndarray,
                        max_dist_m: float = 0.3) -> Optional[Point]:
        r0, c0 = self.world_to_grid(x, y)
        rc = int(math.ceil(max_dist_m / self.resolution)) + 1
        best = None
        best_d = max_dist_m
        for r in range(max(0, r0 - rc), min(self.height, r0 + rc + 1)):
            for c in range(max(0, c0 - rc), min(self.width, c0 + rc + 1)):
                if not free[r, c]:
                    continue
                wx, wy = self.grid_to_world(r, c)
                d = math.hypot(wx - x, wy - y)
                if d < best_d:
                    best_d = d
                    best = (wx, wy)
        return best

    def snap_to_free(self, x: float, y: float, radius: float = 0.0, extra: float = 0.0,
                     max_dist_m: float = 0.3) -> Optional[Point]:
        """Return the centre of the nearest safe cell within max_dist_m, else None."""
        return self._snap_with_mask(x, y, self.free_mask(radius, extra), max_dist_m)

    def segment_free(self, a: Point, b: Point, radius: float = 0.0, extra: float = 0.0,
                     step: Optional[float] = None) -> bool:
        step = step or self.resolution * 0.5
        dist = math.hypot(b[0] - a[0], b[1] - a[1])
        n = max(1, int(math.ceil(dist / step)))
        for i in range(n + 1):
            t = i / n
            if not self.is_free(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, radius, extra):
                return False
        return True

    # ---------------- planning ----------------
    def astar(self, start: Point, goal: Point, radius: float = 0.30, extra: float = 0.0,
              max_expansions: int = 200000,
              avoid: Sequence[Tuple[float, float, float]] = ()) -> Optional[List[Point]]:
        """8-connected A* on the inflated grid. Returns world points start..goal.

        ``avoid`` optionally lists temporary blocked discs ``(x, y, r)`` in world
        metres (used to plan a detour around currently tracked dynamic obstacles).
        A disc that already contains ``start`` is ignored (the robot cannot plan
        its way out of a halo it is already inside; the navigator hard-stops in
        that situation before asking for a detour).
        """
        free = self.free_mask(radius, extra).copy()
        if avoid:
            res = self.resolution
            for ax, ay, ar in avoid:
                if math.hypot(start[0] - ax, start[1] - ay) < ar - 1e-9:
                    continue
                r0, c0 = self.world_to_grid(ax, ay)
                rc = int(math.ceil(ar / res)) + 1
                for r in range(max(0, r0 - rc), min(self.height, r0 + rc + 1)):
                    for c in range(max(0, c0 - rc), min(self.width, c0 + rc + 1)):
                        wx, wy = self.grid_to_world(r, c)
                        if (wx - ax) ** 2 + (wy - ay) ** 2 <= ar * ar:
                            free[r, c] = False
        s = self._snap_with_mask(start[0], start[1], free, max_dist_m=0.35)
        g = self._snap_with_mask(goal[0], goal[1], free, max_dist_m=0.35)
        if s is None or g is None:
            return None
        sr, sc = self.world_to_grid(*s)
        gr, gc = self.world_to_grid(*g)
        if (sr, sc) == (gr, gc):
            return [start, goal]

        h, w = self.height, self.width

        def hcost(r, c):
            return math.hypot(r - gr, c - gc)

        open_heap = [(hcost(sr, sc), 0.0, sr, sc)]
        gscore = {(sr, sc): 0.0}
        parent = {}
        expansions = 0
        neighbours = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
                      (-1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)),
                      (1, -1, math.sqrt(2)), (1, 1, math.sqrt(2))]
        found = False
        while open_heap:
            f, gcst, r, c = heapq.heappop(open_heap)
            if gcst > gscore.get((r, c), float("inf")) + 1e-9:
                continue
            if (r, c) == (gr, gc):
                found = True
                break
            expansions += 1
            if expansions > max_expansions:
                break
            for dr, dc, cost in neighbours:
                nr, nc = r + dr, c + dc
                if not (0 <= nr < h and 0 <= nc < w) or not free[nr, nc]:
                    continue
                if dr != 0 and dc != 0:
                    if not (free[r + dr, c] and free[r, c + dc]):
                        continue  # no corner cutting
                ng = gcst + cost
                if ng < gscore.get((nr, nc), float("inf")):
                    gscore[(nr, nc)] = ng
                    parent[(nr, nc)] = (r, c)
                    heapq.heappush(open_heap, (ng + hcost(nr, nc), ng, nr, nc))
        if not found:
            return None
        cells = [(gr, gc)]
        while cells[-1] != (sr, sc):
            cells.append(parent[cells[-1]])
        cells.reverse()
        pts = [s] + [self.grid_to_world(r, c) for r, c in cells[1:-1]] + [g]
        if avoid:
            return self._shortcut_mask(pts, free)
        return self.shortcut(pts, radius, extra)

    def shortcut(self, pts: List[Point], radius: float = 0.30, extra: float = 0.0) -> List[Point]:
        """Line-of-sight compaction of a dense grid path."""
        if len(pts) <= 2:
            return pts
        out = [pts[0]]
        i = 0
        while i < len(pts) - 1:
            j = len(pts) - 1
            while j > i + 1 and not self.segment_free(pts[i], pts[j], radius, extra):
                j -= 1
            out.append(pts[j])
            i = j
        return out

    def _segment_free_mask(self, a: Point, b: Point, free: np.ndarray) -> bool:
        dist = math.hypot(b[0] - a[0], b[1] - a[1])
        n = max(1, int(math.ceil(dist / (self.resolution * 0.5))))
        for i in range(n + 1):
            t = i / n
            r, c = self.world_to_grid(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
            if not (0 <= r < self.height and 0 <= c < self.width) or not free[r, c]:
                return False
        return True

    def _shortcut_mask(self, pts: List[Point], free: np.ndarray) -> List[Point]:
        """LOS compaction validated against a custom traversability mask (e.g. with avoid discs)."""
        if len(pts) <= 2:
            return pts
        out = [pts[0]]
        i = 0
        while i < len(pts) - 1:
            j = len(pts) - 1
            while j > i + 1 and not self._segment_free_mask(pts[i], pts[j], free):
                j -= 1
            out.append(pts[j])
            i = j
        return out

    def smooth_path(self, pts: List[Point], radius: float = 0.0, extra: float = 0.0,
                    iterations: int = 2, resample_step: float = 0.08) -> List[Point]:
        """Round the corners of a LOS-compacted polyline with Chaikin corner cutting.

        Every smoothing pass is validated against the inflated free-space mask; if a
        pass would cut into an obstacle the previous (safe) polyline is kept.  Two-point
        straight paths are returned unchanged so simple cases stay exact.  The result is
        resampled at ~``resample_step`` so the pure-pursuit controller always has a
        dense, smooth path to follow (fewer stop/steer oscillations at corners).
        """
        if not pts:
            return []
        cur = [(float(p[0]), float(p[1])) for p in pts]
        if len(cur) <= 2:
            return cur
        free = self.free_mask(radius, extra)
        for _ in range(max(0, int(iterations))):
            nxt: List[Point] = [cur[0]]
            for a, b in zip(cur[:-1], cur[1:]):
                q = (0.75 * a[0] + 0.25 * b[0], 0.75 * a[1] + 0.25 * b[1])
                r = (0.25 * a[0] + 0.75 * b[0], 0.25 * a[1] + 0.75 * b[1])
                if math.hypot(q[0] - nxt[-1][0], q[1] - nxt[-1][1]) > 1e-6:
                    nxt.append(q)
                if math.hypot(r[0] - q[0], r[1] - q[1]) > 1e-6:
                    nxt.append(r)
            if math.hypot(cur[-1][0] - nxt[-1][0], cur[-1][1] - nxt[-1][1]) > 1e-6:
                nxt.append(cur[-1])
            if all(self._segment_free_mask(a, b, free) for a, b in zip(nxt[:-1], nxt[1:])):
                cur = nxt
            else:
                break
        if resample_step <= 0 or len(cur) < 2:
            return cur
        # arc-length resample, preserving both endpoints
        cum = [0.0]
        for a, b in zip(cur[:-1], cur[1:]):
            cum.append(cum[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
        total = cum[-1]
        if total <= 1e-6:
            return cur
        n = max(1, int(round(total / max(resample_step, self.resolution * 0.5))))
        out: List[Point] = [cur[0]]
        seg = 0
        for k in range(1, n):
            s = total * k / n
            while seg < len(cur) - 2 and cum[seg + 1] < s:
                seg += 1
            a, b = cur[seg], cur[seg + 1]
            seg_len = cum[seg + 1] - cum[seg]
            u = 0.0 if seg_len < 1e-9 else (s - cum[seg]) / seg_len
            out.append((a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u))
        out.append(cur[-1])
        return out


# ---------------- PGM / PNG codecs ----------------
def read_pgm(path: str | Path) -> np.ndarray:
    data = Path(path).read_bytes()
    tokens = []
    pos = 0
    n = len(data)
    while len(tokens) < 4 and pos < n:
        if data[pos:pos + 1] == b"#":
            while pos < n and data[pos:pos + 1] not in (b"\n", b"\r"):
                pos += 1
            continue
        if data[pos:pos + 1].isspace():
            pos += 1
            continue
        start = pos
        while pos < n and not data[pos:pos + 1].isspace():
            pos += 1
        tokens.append(data[start:pos].decode())
    magic, w, h, maxval = tokens[0], int(tokens[1]), int(tokens[2]), int(tokens[3])
    pos += 1  # single whitespace after maxval
    if magic == "P5":
        arr = np.frombuffer(data, dtype=np.uint8, count=w * h, offset=pos).reshape(h, w)
    elif magic == "P2":
        vals = np.array(data[pos:].split(), dtype=np.int32)
        arr = vals[: w * h].reshape(h, w)
        if maxval != 255:
            arr = (arr.astype(np.float32) / maxval * 255).astype(np.uint8)
    else:
        raise ValueError(f"unsupported PGM magic: {magic}")
    return arr


def write_pgm(path: str | Path, img: np.ndarray) -> None:
    h, w = img.shape
    header = f"P5\n{w} {h}\n255\n".encode()
    Path(path).write_bytes(header + img.astype(np.uint8).tobytes())


def encode_png(img: np.ndarray) -> bytes:
    h, w = img.shape
    raw = b"".join(b"\x00" + img[r].astype(np.uint8).tobytes() for r in range(h))

    def chunk(tag: bytes, payload: bytes) -> bytes:
        return struct.pack(">I", len(payload)) + tag + payload + struct.pack(">I", zlib.crc32(tag + payload) & 0xFFFFFFFF)

    ihdr = struct.pack(">IIBBBBB", w, h, 8, 0, 0, 0, 0)
    return b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b"")
