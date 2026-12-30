"""Waypoint store + validation shared by the annotate page and the navigator."""
from __future__ import annotations

import math
import re
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import yaml

from .config import ROBOT_RADIUS, SNAP_RADIUS
from .gridmap import OccupancyMap

MAX_LABEL_LEN = 32


@dataclass
class Waypoint:
    name: str
    label: str
    x: float
    y: float
    kind: str = "point"
    z: float = 0.0
    yaw: float = 0.0

    @property
    def xy(self) -> Tuple[float, float]:
        return float(self.x), float(self.y)


def normalize_label(label: str) -> str:
    text = re.sub(r"\s+", " ", str(label or "")).strip()
    if any(ord(ch) < 32 or ord(ch) == 127 for ch in text):
        raise ValueError("标签不能包含控制字符")
    if not text:
        raise ValueError("标签不能为空")
    if len(text) > MAX_LABEL_LEN:
        raise ValueError(f"标签长度不能超过 {MAX_LABEL_LEN} 个字符")
    return text


class WaypointStore:
    """In-memory list of waypoints with full validation before every save."""

    def __init__(self, waypoints: Optional[List[Waypoint]] = None, loop: bool = True):
        self.waypoints: List[Waypoint] = list(waypoints or [])
        self.loop = loop
        self._next_index = self._compute_next_index()

    def _compute_next_index(self) -> int:
        used = set()
        for w in self.waypoints:
            m = re.fullmatch(r"W(\d+)", w.name)
            if m:
                used.add(int(m.group(1)))
        n = 1
        while n in used:
            n += 1
        return n

    # ---------- persistence ----------
    @classmethod
    def load(cls, path: str | Path) -> "WaypointStore":
        path = Path(path)
        if not path.exists():
            return cls()
        raw = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
        pts = []
        for item in raw.get("waypoints", []) or []:
            name = str(item["name"]).strip()
            pts.append(Waypoint(name=name, label=str(item.get("label", name)).strip() or name,
                                x=float(item["x"]), y=float(item["y"]), kind=str(item.get("kind", "point")),
                                z=float(item.get("z", 0.0)), yaw=float(item.get("yaw", 0.0))))
        return cls(pts, loop=bool(raw.get("loop", True)))

    def save(self, path: str | Path) -> None:
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        data = {
            "frame_id": "map",
            "loop": self.loop,
            "waypoints": [asdict(w) for w in self.waypoints],
        }
        path.write_text(yaml.safe_dump(data, allow_unicode=True, sort_keys=False), encoding="utf-8")

    # ---------- queries ----------
    def find(self, query: str) -> Optional[Waypoint]:
        q = str(query or "").strip().casefold()
        for w in self.waypoints:
            if w.name.casefold() == q or w.label.casefold() == q:
                return w
        return None

    def to_dict(self) -> List[Dict]:
        return [asdict(w) for w in self.waypoints]

    def set_pose(self, name: str, z: Optional[float] = None, yaw: Optional[float] = None) -> None:
        wp = self._require(name)
        if z is not None:
            wp.z = float(z)
        if yaw is not None:
            wp.yaw = float(yaw)

    # ---------- validation ----------
    def check_labels(self) -> Optional[str]:
        seen: Dict[str, str] = {}
        for w in self.waypoints:
            if not re.fullmatch(r"[A-Za-z0-9_]+", w.name):
                return f"点名 '{w.name}' 只能包含字母、数字、下划线"
            try:
                label = normalize_label(w.label)
            except ValueError as exc:
                return f"{w.name}: {exc}"
            key = label.casefold()
            if key in seen:
                return f"标签 '{label}' 与 {seen[key]} 重复"
            seen[key] = w.name
        # names and labels share one namespace
        for w in self.waypoints:
            key = w.name.casefold()
            for other in self.waypoints:
                if other is not w and other.label.casefold() == key:
                    return f"点名 '{w.name}' 与其他点的标签冲突"
        return None

    def validate(self, omap: OccupancyMap, radius: float = ROBOT_RADIUS) -> Dict:
        """Validate label uniqueness, safety clearance and A* connectivity of every leg."""
        result: Dict = {"ok": True, "errors": [], "segments": []}
        err = self.check_labels()
        if err:
            result["ok"] = False
            result["errors"].append(err)
        for w in self.waypoints:
            if not omap.is_free(w.x, w.y, radius=radius):
                result["ok"] = False
                result["errors"].append(f"{w.name} 不在安全区域内（净距不足）")
        n = len(self.waypoints)
        pairs = [(i, (i + 1) % n) for i in range(n)] if self.loop and n >= 2 else [(i, i + 1) for i in range(n - 1)]
        for i, j in pairs:
            a, b = self.waypoints[i], self.waypoints[j]
            path = omap.astar(a.xy, b.xy, radius=radius)
            seg = {"from": a.name, "to": b.name, "ok": path is not None, "closed": j == 0,
                   "length_m": round(path_length(path), 3) if path else None}
            result["segments"].append(seg)
            if path is None:
                result["ok"] = False
                result["errors"].append(f"{a.name} → {b.name} 之间 A* 不可达")
        return result

    # ---------- mutation (annotate page) ----------
    def add(self, x: float, y: float, omap: OccupancyMap, label: Optional[str] = None,
            radius: float = ROBOT_RADIUS) -> Waypoint:
        snapped = omap.snap_to_free(x, y, radius=radius, max_dist_m=SNAP_RADIUS)
        if snapped is None:
            raise ValueError("该位置不在可通行区域内（距离障碍物太近）")
        name = f"W{self._next_index}"
        candidate = Waypoint(name=name, label=normalize_label(label or name), x=snapped[0], y=snapped[1],
                             kind="start" if not self.waypoints else "point", z=0.0, yaw=0.0)
        self.waypoints.append(candidate)
        self._next_index += 1
        self._reindex_kinds()
        verdict = self.validate(omap, radius)
        if not verdict["ok"]:
            self.waypoints.pop()
            self._next_index -= 1
            self._reindex_kinds()
            raise ValueError("；".join(verdict["errors"]))
        return candidate

    def update(self, name: str, label: Optional[str] = None, new_name: Optional[str] = None,
               x: Optional[float] = None, y: Optional[float] = None,
               omap: Optional[OccupancyMap] = None, radius: float = ROBOT_RADIUS) -> Waypoint:
        wp = self._require(name)
        old = Waypoint(**asdict(wp))
        if label is not None:
            wp.label = normalize_label(label)
        if new_name is not None and new_name != wp.name:
            new_name = new_name.strip()
            if not re.fullmatch(r"[A-Za-z0-9_]+", new_name):
                raise ValueError("点名只能包含字母、数字、下划线")
            if any(w.name.casefold() == new_name.casefold() for w in self.waypoints if w is not wp):
                raise ValueError(f"点名 '{new_name}' 已存在")
            wp.name = new_name
        if x is not None and y is not None and omap is not None:
            snapped = omap.snap_to_free(x, y, radius=radius, max_dist_m=SNAP_RADIUS)
            if snapped is None:
                restore(wp, old)
                raise ValueError("该位置不在可通行区域内")
            wp.x, wp.y = snapped
        if omap is not None:
            verdict = self.validate(omap, radius)
            if not verdict["ok"]:
                restore(wp, old)
                raise ValueError("；".join(verdict["errors"]))
        return wp

    def remove(self, name: str, omap: Optional[OccupancyMap] = None,
               radius: float = ROBOT_RADIUS) -> None:
        wp = self._require(name)
        idx = self.waypoints.index(wp)
        self.waypoints.pop(idx)
        if omap is not None:
            verdict = self.validate(omap, radius)
            if not verdict["ok"]:
                self.waypoints.insert(idx, wp)
                raise ValueError("；".join(verdict["errors"]))
        self._reindex_kinds()

    def _require(self, name: str) -> Waypoint:
        for w in self.waypoints:
            if w.name == name:
                return w
        raise ValueError(f"未找到点位 {name}")

    def _reindex_kinds(self) -> None:
        for i, w in enumerate(self.waypoints):
            w.kind = "start" if i == 0 else "point"


def restore(wp: Waypoint, old: Waypoint) -> None:
    wp.name, wp.label, wp.x, wp.y, wp.kind = old.name, old.label, old.x, old.y, old.kind


def path_length(pts: Optional[List[Tuple[float, float]]]) -> float:
    if not pts or len(pts) < 2:
        return 0.0
    return sum(math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1]) for i in range(len(pts) - 1))
