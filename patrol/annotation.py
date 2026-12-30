"""Interactive waypoint annotation session.

Ported feature-for-feature from the reference repo's ``scripts/annotate_waypoints.py``
so the single web page can annotate and drive with the same full toolset:

* click-to-add with safe-cell snapping (safe click -> same cell centre; unsafe
  click -> nearest safe cell inside ``snap_radius``, preferring larger clearance);
* every add / save validates A* reachability between neighbours and the loop
  closure back to the first point;
* automatic kind classification ``start / turn / pass`` from the turn angle;
* per-point editable unique label (names and labels share one namespace);
* undo / clear / save with YAML + ``.audit.json`` archive;
* after save the draft is locked until it is reloaded for further editing.

Coordinates are world metres; the grid comes from :class:`patrol.gridmap.OccupancyMap`.
"""
from __future__ import annotations

import json
import math
import threading
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import yaml

from .config import PATH_PADDING, ROBOT_RADIUS, SNAP_RADIUS, TURN_THRESHOLD_DEG
from .gridmap import OccupancyMap
from .waypoints import Waypoint, normalize_label


def wrap_angle(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def turn_angle_deg(prev: dict, cur: dict, nxt: dict) -> float:
    ax, ay = cur["x"] - prev["x"], cur["y"] - prev["y"]
    bx, by = nxt["x"] - cur["x"], nxt["y"] - cur["y"]
    if math.hypot(ax, ay) < 1e-9 or math.hypot(bx, by) < 1e-9:
        return 0.0
    return abs(math.degrees(wrap_angle(math.atan2(by, bx) - math.atan2(ay, ax))))


class AnnotationSession:
    def __init__(self, omap: OccupancyMap, out_path: str | Path, loop: bool = True,
                 turn_threshold_deg: float = TURN_THRESHOLD_DEG, snap_radius: float = SNAP_RADIUS,
                 radius: float = ROBOT_RADIUS, extra: float = PATH_PADDING):
        self.omap = omap
        self.out_path = Path(out_path)
        self.loop = bool(loop)
        self.turn_threshold = float(turn_threshold_deg)
        self.snap_radius = float(snap_radius)
        self.radius = float(radius)
        self.extra = float(extra)
        self.points: List[Dict] = []
        self.saved = False
        self.lock = threading.RLock()
        self.load_warning = ""
        try:
            self._load_existing()
        except ValueError as exc:
            self.points = []
            self.load_warning = f"已有标定无法载入（{exc}），已从空白开始"
        self._refresh()

    # ------------------------------------------------------------ helpers
    def _free_mask(self):
        return self.omap.free_mask(self.radius, self.extra)

    def _cell_clearance(self, r: int, c: int) -> float:
        return float(self.omap.clearance[r, c])

    def _astar_leg(self, a: Dict, b: Dict) -> Optional[Dict]:
        path = self.omap.astar((a["x"], a["y"]), (b["x"], b["y"]), radius=self.radius, extra=self.extra)
        if path is None and self.extra > 0:
            path = self.omap.astar((a["x"], a["y"]), (b["x"], b["y"]), radius=self.radius, extra=0.0)
        if path is None:
            return None
        length = sum(math.hypot(path[i + 1][0] - path[i][0], path[i + 1][1] - path[i][1])
                     for i in range(len(path) - 1))
        return {"points": len(path), "length_m": length,
                "path": [[round(float(p[0]), 4), round(float(p[1]), 4)] for p in path]}

    def _leg_specs(self) -> List[Tuple[int, int]]:
        pts = self.points
        specs = [(i, i + 1) for i in range(len(pts) - 1)]
        if self.loop and len(pts) >= 2:
            specs.append((len(pts) - 1, 0))
        return specs

    def _refresh(self) -> None:
        n = len(self.points)
        for i, p in enumerate(self.points):
            p["name"] = f"W{i + 1}"
            p.setdefault("label", p["name"])
            p.setdefault("z", 0.0)
            p.setdefault("yaw", 0.0)
            r, c = self.omap.world_to_grid(p["x"], p["y"])
            p["clearance_m"] = float(self.omap.clearance[r, c]) if self.omap.in_bounds(r, c) else 0.0
            p["kind"] = "start" if i == 0 else "pass"
            p["turn_deg"] = None
            if i == 0:
                continue
            if i + 1 < n:
                nxt = self.points[i + 1]
            elif self.loop:
                nxt = self.points[0]
            else:
                continue
            p["turn_deg"] = float(turn_angle_deg(self.points[i - 1], p, nxt))
            p["kind"] = "turn" if p["turn_deg"] >= self.turn_threshold else "pass"

    def _snap_click(self, x: float, y: float) -> Tuple[Optional[Tuple[float, float]], Optional[str]]:
        res = self.omap.resolution
        if not (math.isfinite(x) and math.isfinite(y)):
            return None, "点击坐标无效"
        row, col = self.omap.world_to_grid(x, y)
        if not self.omap.in_bounds(row, col):
            return None, "点击位置在地图外"
        free = self._free_mask()
        if free[row, col]:
            # already safe: snap to the centre of the same cell
            return self.omap.grid_to_world(row, col), None
        if self.snap_radius <= 0:
            return None, "该点在占用/未知或膨胀区内；没有开启吸附"
        rc = int(math.ceil(self.snap_radius / res))
        best = None
        best_key = None
        for r in range(max(0, row - rc), min(self.omap.height, row + rc + 1)):
            for c in range(max(0, col - rc), min(self.omap.width, col + rc + 1)):
                if not free[r, c]:
                    continue
                cx, cy = self.omap.grid_to_world(r, c)
                d = math.hypot(cx - x, cy - y)
                if d <= self.snap_radius + 1e-9:
                    key = (d, -self._cell_clearance(r, c))
                    if best_key is None or key < best_key:
                        best_key = key
                        best = (cx, cy)
        if best is None:
            return None, f"该点不安全，且 {self.snap_radius:.2f} m 内无可站立的空闲格"
        return best, None

    # ------------------------------------------------------------ persistence
    def _load_points(self) -> List[Dict]:
        if not self.out_path.is_file():
            return []
        raw = yaml.safe_load(self.out_path.read_text(encoding="utf-8")) or {}
        items = raw.get("waypoints") or []
        loaded: List[Dict] = []
        for idx, item in enumerate(items):
            name = str(item.get("name", f"W{idx + 1}"))
            snapped, err = self._snap_click(float(item["x"]), float(item["y"]))
            if err:
                raise ValueError(f"已有 {name} 无法载入：{err}")
            sx, sy = snapped
            candidate = {"x": float(sx), "y": float(sy), "name": name}
            if loaded and self._astar_leg(loaded[-1], candidate) is None:
                raise ValueError(f"已有路线 {loaded[-1].get('name')}→{name} 在 A* 中不可达，不能载入")
            label = normalize_label(item.get("label", name))
            existing = next((p for p in loaded if str(p.get("label", p["name"])).casefold() == label.casefold()), None)
            if existing is not None:
                raise ValueError(f"已有路线中标签“{label}”重复（{existing['name']} 与 {name}）")
            if any(str(p["name"]).casefold() == label.casefold() for p in loaded):
                raise ValueError(f"已有路线中标签“{label}”与另一个点的点名冲突")
            loaded.append({"name": name, "x": float(sx), "y": float(sy), "label": label,
                           "z": float(item.get("z", 0.0)), "yaw": float(item.get("yaw", 0.0))})
        if self.loop and len(loaded) >= 2 and self._astar_leg(loaded[-1], loaded[0]) is None:
            raise ValueError("已有路线在 loop 模式下末点回起点不可达，不能载入")
        for i, p in enumerate(loaded):
            p["name"] = f"W{i + 1}"
        return loaded

    def _load_existing(self) -> None:
        self.points = self._load_points()

    # ------------------------------------------------------------ payload
    def payload(self, ok: bool = True, message: str = "") -> Dict:
        with self.lock:
            self._refresh()
            legs = []
            if len(self.points) >= 2:
                for i, j in self._leg_specs():
                    leg = self._astar_leg(self.points[i], self.points[j])
                    entry: Dict = {"from": self.points[i]["name"], "to": self.points[j]["name"],
                                   "ok": leg is not None, "closed": j == 0}
                    if leg is not None:
                        entry.update(leg)
                    else:
                        entry["reason"] = "no_path"
                    legs.append(entry)
            return {
                "ok": bool(ok),
                "message": message,
                "out": str(self.out_path),
                "loop": self.loop,
                "turn_threshold_deg": self.turn_threshold,
                "snap_radius": self.snap_radius,
                "waypoints": [dict(p) for p in self.points],
                "legs": legs,
                "total_length_m": float(sum(l.get("length_m", 0.0) for l in legs)),
                "saved": self.saved,
                "load_warning": self.load_warning,
            }

    # ------------------------------------------------------------ mutations
    def add(self, x: float, y: float, z: float | None = None, yaw: float | None = None) -> Tuple[Dict, int]:
        with self.lock:
            if self.saved:
                return self.payload(ok=False, message="已保存，已锁定；点击「重新载入已保存」后可继续编辑"), 409
            snapped, err = self._snap_click(float(x), float(y))
            if err:
                return self.payload(ok=False, message=err), 400
            try:
                pz = 0.0 if z is None else float(z)
                pyaw = 0.0 if yaw is None else float(yaw)
            except (TypeError, ValueError):
                return self.payload(ok=False, message="z / yaw 必须是数字"), 400
            if not (math.isfinite(pz) and -2.0 <= pz <= 6.0):
                return self.payload(ok=False, message="z 超出合理范围（-2 ~ 6 m）"), 400
            if not math.isfinite(pyaw):
                return self.payload(ok=False, message="yaw 必须是有限数字"), 400
            pyaw = wrap_angle(pyaw)
            sx, sy = snapped
            candidate = {"x": float(sx), "y": float(sy), "z": pz, "yaw": pyaw}
            if self.points:
                if self._astar_leg(self.points[-1], candidate) is None:
                    return self.payload(ok=False, message="上一个过程点到该点 A* 不可达，未添加"), 409
                if self.loop and self._astar_leg(candidate, self.points[0]) is None:
                    return self.payload(ok=False, message="该点回起点不可达，loop 路线无法闭合，未添加"), 409
            candidate["label"] = f"W{len(self.points) + 1}"
            self.points.append(candidate)
            dist_shift = math.hypot(sx - float(x), sy - float(y))
            return self.payload(
                ok=True,
                message=(f"已添加新过程点（默认标签 {candidate['label']}，z={pz:.2f} m，"
                         f"yaw={math.degrees(pyaw):.0f}°）；吸附位移 {dist_shift:.3f} m"),
            ), 200

    def set_pose(self, name: str, z: float | None = None, yaw: float | None = None) -> Tuple[Dict, int]:
        """Edit z / yaw of an existing draft point (3D annotation support)."""
        with self.lock:
            if self.saved:
                return self.payload(ok=False, message="已保存，已锁定；请先重新载入再编辑"), 409
            target = next((p for p in self.points if p["name"] == str(name)), None)
            if target is None:
                return self.payload(ok=False, message=f"找不到过程点 {name}"), 404
            try:
                if z is not None:
                    pz = float(z)
                    if not (math.isfinite(pz) and -2.0 <= pz <= 6.0):
                        return self.payload(ok=False, message="z 超出合理范围（-2 ~ 6 m）"), 400
                    target["z"] = pz
                if yaw is not None:
                    pyaw = float(yaw)
                    if not math.isfinite(pyaw):
                        return self.payload(ok=False, message="yaw 必须是有限数字"), 400
                    target["yaw"] = wrap_angle(pyaw)
            except (TypeError, ValueError):
                return self.payload(ok=False, message="z / yaw 必须是数字"), 400
            self._refresh()
            return self.payload(ok=True, message=f"{target['name']} 已更新 z={target.get('z', 0.0):.2f} m、"
                                                 f"yaw={math.degrees(target.get('yaw', 0.0)):.0f}°"), 200

    def set_label(self, name: str, label: str) -> Tuple[Dict, int]:
        with self.lock:
            if self.saved:
                return self.payload(ok=False, message="已保存，不能再修改标签"), 409
            try:
                clean = normalize_label(label)
            except ValueError as exc:
                return self.payload(ok=False, message=str(exc)), 400
            target = next((p for p in self.points if p["name"] == str(name)), None)
            if target is None:
                return self.payload(ok=False, message=f"找不到过程点 {name}"), 404
            duplicate = next(
                (p for p in self.points if p is not target and (
                    str(p["name"]).casefold() == clean.casefold()
                    or str(p.get("label", p["name"])).casefold() == clean.casefold()
                )),
                None,
            )
            if duplicate is not None:
                return self.payload(
                    ok=False,
                    message=f"标签“{clean}”与 {duplicate['name']} 的点名/标签冲突，标签必须唯一（不区分大小写）",
                ), 409
            target["label"] = clean
            self._refresh()
            return self.payload(ok=True, message=f"{target['name']} 已设置标签“{clean}”"), 200

    def undo(self) -> Tuple[Dict, int]:
        with self.lock:
            if self.saved:
                return self.payload(ok=False, message="已保存，已锁定；点击「重新载入已保存」后可继续编辑"), 409
            if self.points:
                self.points.pop()
                return self.payload(message="已撤销最后一个点"), 200
            return self.payload(ok=False, message="还没有点可撤销"), 400

    def clear(self) -> Tuple[Dict, int]:
        with self.lock:
            if self.saved:
                return self.payload(ok=False, message="已保存，已锁定；点击「重新载入已保存」后可继续编辑"), 409
            self.points = []
            return self.payload(message="已清空"), 200

    def save(self) -> Tuple[Dict, int]:
        with self.lock:
            if self.saved:
                return self.payload(ok=False, message="当前草稿没有未保存修改"), 409
            if len(self.points) < 2:
                return self.payload(ok=False, message="至少需要2个过程点才能保存"), 400
            self._refresh()
            free = self._free_mask()
            for p in self.points:
                r, c = self.omap.world_to_grid(p["x"], p["y"])
                if not self.omap.in_bounds(r, c) or not free[r, c]:
                    return self.payload(ok=False, message=f"{p['name']} 不在安全空闲区，不能保存"), 400
                try:
                    clean = normalize_label(p.get("label", p["name"]))
                except ValueError as exc:
                    return self.payload(ok=False, message=f"{p['name']}：{exc}"), 400
                key = clean.casefold()
                conflict = next(
                    (q["name"] for q in self.points if q is not p and (
                        str(q["name"]).casefold() == key
                        or str(q.get("label", q["name"])).casefold() == key
                    )),
                    None,
                )
                if conflict is not None:
                    return self.payload(ok=False, message=f"标签“{clean}”与 {conflict} 的点名/标签冲突，必须唯一"), 409
                p["label"] = clean
            for i, j in self._leg_specs():
                if self._astar_leg(self.points[i], self.points[j]) is None:
                    return self.payload(ok=False, message=f"{self.points[i]['name']}->{self.points[j]['name']} 无可行路径"), 409
            result = self.payload(ok=True, message="校验通过，已保存")
            rows = []
            for p in self.points:
                row = {"name": p["name"], "x": round(float(p["x"]), 6), "y": round(float(p["y"]), 6),
                       "z": round(float(p.get("z", 0.0)), 4),
                       "yaw": round(float(p.get("yaw", 0.0)), 5),
                       "kind": p["kind"], "label": p["label"]}
                if p["turn_deg"] is not None:
                    row["turn_deg"] = round(float(p["turn_deg"]), 2)
                row["clearance_m"] = round(float(p["clearance_m"]), 4)
                rows.append(row)
            document = {"frame_id": "map", "loop": self.loop,
                        "turn_threshold_deg": self.turn_threshold, "waypoints": rows}
            self.out_path.parent.mkdir(parents=True, exist_ok=True)
            self.out_path.write_text(yaml.safe_dump(document, sort_keys=False, allow_unicode=True),
                                     encoding="utf-8")
            audit = self.out_path.with_suffix(".audit.json")
            audit.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
            self.saved = True
            result = self.payload(ok=True, message=f"已保存 {self.out_path}（审计 {audit.name}）")
            return result, 200

    def reload_saved(self) -> Tuple[Dict, int]:
        """Reload the saved YAML into the editable draft (unlocks after save)."""
        with self.lock:
            try:
                self.points = self._load_points()
            except ValueError as exc:
                return self.payload(ok=False, message=f"已保存标定无法载入：{exc}"), 409
            self.saved = False
            self.load_warning = ""
            return self.payload(message="已载入已保存的标定，可继续编辑"), 200

    def reset_for_map(self) -> None:
        """Called after the occupancy map is hot-swapped: drop the draft, keep only
        waypoints from the saved YAML that are still valid on the new map."""
        with self.lock:
            try:
                self.points = self._load_points()
                self.load_warning = ""
            except ValueError as exc:
                self.points = []
                self.load_warning = f"已有标定不适用于新地图（{exc}），已从空白开始"
            self.saved = False

    # ------------------------------------------------------------ adapters
    def as_waypoints(self) -> List[Waypoint]:
        with self.lock:
            self._refresh()
            return [Waypoint(p["name"], p["label"], float(p["x"]), float(p["y"]), p["kind"],
                             float(p.get("z", 0.0)), float(p.get("yaw", 0.0)))
                    for p in self.points]
