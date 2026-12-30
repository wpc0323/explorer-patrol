"""LAN HTTP server: one merged page (control + annotation) and its JSON APIs."""
from __future__ import annotations

import base64
import json
import math
import mimetypes
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

import numpy as np

from .annotation import AnnotationSession
from .config import (
    CAM_HFOV_DEG,
    CAM_RANGE_M,
    OBSTACLE_MEMORY_S,
    PATH_PADDING,
    ROBOT_RADIUS,
    SNAP_RADIUS,
    TELEOP_TIMEOUT_S,
    TURN_THRESHOLD_DEG,
    WEB_DIR,
)
from .gridmap import OccupancyMap
from .map3d import Map3D
from .mapping import MappingSession
from .navigator import Navigator
from .waypoints import WaypointStore

MODES = ("nav", "annotate", "mapping")


class PatrolRuntime:
    """Shared state between the simulation loop and HTTP handlers."""

    def __init__(self, omap: OccupancyMap, session: AnnotationSession, nav: Navigator,
                 mapping: MappingSession | None = None, map_name: str | None = None,
                 map3d: Map3D | None = None):
        self.omap = omap
        self.session = session
        # The store is rebuilt from the annotation draft after every mutation, so
        # navigation (goto_waypoint / /api/state) always sees exactly what is on screen.
        self.store = WaypointStore(session.as_waypoints(), loop=session.loop)
        self.nav = nav
        self.mapping = mapping if mapping is not None else MappingSession()
        # 3D point cloud / height map of the active map (display & annotation z);
        # mapping mode shows the live mapping.map3d instead (see active_map3d()).
        self.map3d = map3d
        self.active_mode = "nav"
        self._teleop_cmd = None
        self._teleop_until = 0.0
        self._scan = None
        self._scan_seq = 0
        self._cloud = None
        self._cloud_seq = 0
        self.lock = threading.RLock()
        self.latest: dict = {"sim_time": 0.0, "pose": {"x": 0.0, "y": 0.0, "yaw": 0.0},
                             "velocity": {"vx": 0.0, "vy": 0.0},
                             "obstacles": [], "fov": None}
        self.running = True
        # bumped whenever the active occupancy map is swapped (save map -> hot switch)
        self.map_version = 1
        self.map_name = map_name
        self._map_payload = self._build_map_payload()

    # ---------- mode / teleop (web thread writes, sim thread reads) ----------
    def set_mode(self, mode: str) -> bool:
        if mode not in MODES:
            return False
        with self.lock:
            self.active_mode = mode
            if mode != "mapping":
                self.clear_teleop()
        return True

    def set_teleop(self, vx: float, vy: float, wz: float) -> None:
        vx = max(-0.7, min(0.7, float(vx)))
        vy = max(-0.7, min(0.7, float(vy)))
        wz = max(-0.9, min(0.9, float(wz)))
        with self.lock:
            if abs(vx) < 1e-6 and abs(vy) < 1e-6 and abs(wz) < 1e-6:
                self._teleop_cmd = None
                self._teleop_until = 0.0
            else:
                self._teleop_cmd = (vx, vy, wz)
                self._teleop_until = time.monotonic() + TELEOP_TIMEOUT_S

    def clear_teleop(self) -> None:
        self._teleop_cmd = None
        self._teleop_until = 0.0

    def teleop_command(self, now: float | None = None):
        now = time.monotonic() if now is None else now
        with self.lock:
            if self._teleop_cmd is None or now > self._teleop_until:
                return None
            return self._teleop_cmd

    # ---------- real 2D scan fed by scripts/real_sensor_bridge.py ----------
    def update_scan(self, ranges, angle_min: float = -math.pi, angle_increment=None,
                    range_max: float = 6.0, source: str = "lidar") -> int:
        arr = []
        for v in ranges:
            if v is None:
                arr.append(math.nan)
            else:
                try:
                    arr.append(float(v))
                except (TypeError, ValueError):
                    arr.append(math.nan)
        if not arr:
            raise ValueError("ranges 为空")
        inc = float(angle_increment) if angle_increment is not None else 2.0 * math.pi / len(arr)
        with self.lock:
            self._scan_seq += 1
            self._scan = {"seq": self._scan_seq, "ranges": arr, "angle_min": float(angle_min),
                          "angle_increment": inc, "range_max": float(range_max),
                          "stamp": time.monotonic(), "source": str(source)}
            return self._scan_seq

    def latest_scan(self, max_age_s: float = 0.8):
        now = time.monotonic()
        with self.lock:
            s = self._scan
            if s is None or now - s["stamp"] > max_age_s:
                return None
            return dict(s)

    # ---------- real 3D point cloud fed by scripts/real_sensor_bridge.py ----------
    def update_cloud(self, points, frame: str = "base_link", source: str = "lidar") -> int:
        arr = np.asarray(points, dtype=np.float32)
        if arr.ndim != 2 or arr.shape[1] < 3 or arr.shape[0] == 0:
            raise ValueError("点云为空或格式不是 N×3")
        arr = arr[:, :3]
        arr = arr[np.isfinite(arr).all(axis=1)]
        if arr.shape[0] == 0:
            raise ValueError("点云没有有效点")
        if arr.shape[0] > 20000:
            arr = arr[:20000]
        with self.lock:
            self._cloud_seq += 1
            self._cloud = {"seq": self._cloud_seq, "points": arr.copy(), "frame": str(frame),
                           "source": str(source), "stamp": time.monotonic()}
            return self._cloud_seq

    def latest_cloud(self, max_age_s: float = 0.8):
        now = time.monotonic()
        with self.lock:
            c = self._cloud
            if c is None or now - c["stamp"] > max_age_s:
                return None
            return {"seq": c["seq"], "points": c["points"], "frame": c["frame"],
                    "source": c["source"], "stamp": c["stamp"]}

    # ---------- called by the simulation loop ----------
    def publish(self, robot, tracks: list, fov: dict) -> None:
        vx, vy = robot.velocity_world()
        x, y, yaw = robot.pose()
        try:
            pz = float(robot.pose_z())
        except Exception:
            pz = 0.0
        with self.lock:
            self.latest = {
                "sim_time": round(robot.sim_time, 2),
                "pose": {"x": round(x, 3), "y": round(y, 3), "z": round(pz, 3), "yaw": round(yaw, 4)},
                "velocity": {"vx": round(vx, 3), "vy": round(vy, 3)},
                "obstacles": tracks,
                "fov": fov,
            }

    def active_map3d(self) -> Map3D:
        with self.lock:
            if self.active_mode == "mapping":
                return self.mapping.map3d
            if self.map3d is not None:
                return self.map3d
            return self.mapping.map3d

    def map3d_payload(self) -> dict:
        m3 = self.active_map3d()
        with self.lock:
            return m3.payload(map_version=self.map_version, map_name=self.map_name)

    def _build_map_payload(self) -> dict:
        omap = self.omap
        disp = np.full((omap.height, omap.width), 2, dtype=np.uint8)  # 2 = unknown
        free_cells = (~omap.occ) & (~omap.unknown)
        disp[free_cells] = 0
        disp[omap.occ] = 1
        safe = omap.free_mask(ROBOT_RADIUS, PATH_PADDING)
        inflated = (free_cells & (~safe)).astype(np.uint8)
        return {
            "width": int(omap.width),
            "height": int(omap.height),
            "resolution": float(omap.resolution),
            "origin": [float(omap.origin[0]), float(omap.origin[1])],
            "occ_b64": base64.b64encode(disp.tobytes()).decode("ascii"),
            "inflated_b64": base64.b64encode(inflated.tobytes()).decode("ascii"),
            "robot_radius": ROBOT_RADIUS,
            "path_padding": PATH_PADDING,
            "snap_radius": SNAP_RADIUS,
            "turn_threshold_deg": TURN_THRESHOLD_DEG,
            "loop": self.session.loop,
            "camera": {"hfov_deg": CAM_HFOV_DEG, "range_m": CAM_RANGE_M, "memory_s": OBSTACLE_MEMORY_S},
        }

    def map_payload(self) -> dict:
        payload = dict(self._map_payload)
        payload["map_version"] = self.map_version
        payload["map_name"] = self.map_name
        return payload

    def reload_map(self, yaml_path, allow_goto: bool = True) -> OccupancyMap:
        """Hot-swap the active map from a saved yaml (used right after mapping.save).

        Annotation/navigation/perception all switch to the new grid immediately, the
        annotation draft is re-validated against it, and auto-goto is enabled because
        the map now describes the real area we just mapped.
        """
        omap = OccupancyMap.load(yaml_path)
        # load the saved 3D cloud/height map (if any) together with the 2D map
        p3 = Path(str(yaml_path)).with_suffix(".3d.npz")
        new_map3d = None
        if p3.is_file():
            try:
                new_map3d = Map3D.load(p3)
            except Exception:
                new_map3d = None
        if new_map3d is None:
            new_map3d = Map3D(origin=omap.origin, size_m=omap.width * omap.resolution,
                              resolution=omap.resolution)
        with self.lock:
            self.omap = omap
            self.session.omap = omap
            self.session.reset_for_map()
            self.map3d = new_map3d
            self.nav.rebind_map(omap, goto_enabled=bool(allow_goto), map3d=new_map3d)
            self.map_version += 1
            self.map_name = Path(str(yaml_path)).stem
            self.sync_store()
            self._map_payload = self._build_map_payload()
        return omap

    def sync_store(self) -> None:
        with self.lock:
            self.store = WaypointStore(self.session.as_waypoints(), loop=self.session.loop)

    def state_payload(self) -> dict:
        with self.lock:
            base = dict(self.latest)
            waypoints = self.store.to_dict()
        nav = self.nav.snapshot()
        return {**base, "nav": nav, "waypoints": waypoints,
                "mode": self.active_mode,
                "map_version": self.map_version, "map_name": self.map_name,
                "teleop_active": self.teleop_command() is not None}


class _Handler(BaseHTTPRequestHandler):
    server_version = "ExplorerPatrol/0.2"
    runtime: PatrolRuntime

    # ---------- helpers ----------
    def _send_json(self, obj: dict, status: int = 200) -> None:
        body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _send_bytes(self, data: bytes, ctype: str, status: int = 200) -> None:
        self.send_response(status)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def _redirect(self, location: str) -> None:
        self.send_response(302)
        self.send_header("Location", location)
        self.send_header("Content-Length", "0")
        self.end_headers()

    def _read_json(self) -> dict:
        length = int(self.headers.get("Content-Length", "0") or 0)
        if length > 2_000_000:
            raise ValueError("请求体过大")
        raw = self.rfile.read(length) if length > 0 else b"{}"
        return json.loads(raw.decode("utf-8") or "{}")

    def log_message(self, fmt: str, *args) -> None:  # keep the console quiet
        pass

    # ---------- GET ----------
    def do_GET(self) -> None:  # noqa: N802
        path = urlparse(self.path).path
        rt = self.runtime
        if path in ("/", "/index.html"):
            return self._send_bytes((WEB_DIR / "control.html").read_bytes(), "text/html; charset=utf-8")
        if path in ("/annotate", "/annotate.html"):
            return self._redirect("/")
        if path.startswith("/static/"):
            name = path[len("/static/"):]
            if ".." in name or "\\" in name or name.startswith("/"):
                return self._send_bytes(b"bad path", "text/plain", 400)
            f = (WEB_DIR / name).resolve()
            try:
                f.relative_to(WEB_DIR.resolve())
            except ValueError:
                return self._send_bytes(b"bad path", "text/plain", 400)
            if not f.is_file():
                return self._send_bytes(b"not found", "text/plain", 404)
            ctype = mimetypes.guess_type(str(f))[0] or "application/octet-stream"
            if ctype.startswith("text/") or ctype in ("application/javascript",):
                ctype += "; charset=utf-8"
            return self._send_bytes(f.read_bytes(), ctype)
        if path == "/api/map":
            return self._send_json(rt.map_payload())
        if path == "/api/map3d":
            return self._send_json(rt.map3d_payload())
        if path == "/api/state":
            return self._send_json(rt.state_payload())
        if path == "/api/annotate/state":
            return self._send_json(rt.session.payload(message="ready"))
        if path == "/api/mapping/state":
            payload = rt.mapping.state()
            payload["teleop_active"] = rt.teleop_command() is not None
            payload["mode"] = rt.active_mode
            return self._send_json(payload)
        if path == "/api/sensor/cloud":
            c = rt.latest_cloud(max_age_s=5.0)
            return self._send_json({"ok": True, "has_cloud": c is not None,
                                    "seq": 0 if c is None else c["seq"],
                                    "count": 0 if c is None else int(c["points"].shape[0])})
        return self._send_bytes(b"not found", "text/plain", 404)

    # ---------- POST ----------
    def do_POST(self) -> None:  # noqa: N802
        path = urlparse(self.path).path
        rt = self.runtime
        try:
            body = self._read_json()
        except Exception:
            return self._send_json({"ok": False, "message": "请求体不是合法 JSON"}, 400)

        if path == "/api/goto_point":
            try:
                x, y = float(body["x"]), float(body["y"])
            except (KeyError, TypeError, ValueError):
                return self._send_json({"ok": False, "error": "缺少坐标 x / y"}, 400)
            rt.clear_teleop()
            try:
                gz = body.get("z")
                gyaw = body.get("yaw")
                if gz is None:
                    gz = rt.active_map3d().ground_z_at(x, y)
                rev = rt.nav.request_goto_point(x, y, z=float(gz), yaw=float(gyaw or 0.0))
            except (TypeError, ValueError):
                return self._send_json({"ok": False, "error": "坐标 / z / yaw 无效"}, 400)
            return self._send_json({"ok": True, "revision": rev})
        if path == "/api/goto_waypoint":
            name = str(body.get("name", ""))
            with rt.lock:
                wp = rt.store.find(name)
            if wp is None:
                return self._send_json({"ok": False, "error": f"未找到点位 {name}"}, 404)
            rt.clear_teleop()
            rev = rt.nav.request_goto_waypoint(wp)
            return self._send_json({"ok": True, "revision": rev})
        if path == "/api/mission":
            names = body.get("names")
            if names is None:
                names = body.get("targets")
            if not isinstance(names, list) or not names:
                return self._send_json({"ok": False, "error": "巡检队列为空"}, 400)
            with rt.lock:
                wps = []
                for nm in names:
                    wp = rt.store.find(str(nm))
                    if wp is None:
                        return self._send_json({"ok": False, "error": f"未找到点位 {nm}"}, 404)
                    wps.append(wp)
            rt.clear_teleop()
            rev = rt.nav.request_mission(wps, bool(body.get("loop", False)))
            return self._send_json({"ok": True, "revision": rev, "count": len(wps),
                                    "loop": bool(body.get("loop", False))})
        if path == "/api/stop":
            rt.clear_teleop()
            rev = rt.nav.request_stop()
            return self._send_json({"ok": True, "revision": rev})
        if path == "/api/mode":
            mode = str(body.get("mode", ""))
            if not rt.set_mode(mode):
                return self._send_json({"ok": False, "error": f"未知模式 {mode}"}, 400)
            return self._send_json({"ok": True, "mode": mode})
        if path == "/api/teleop":
            if rt.active_mode != "mapping":
                return self._send_json({"ok": False, "error": "请先切到建图模式"}, 409)
            try:
                vx, vy, wz = float(body.get("vx", 0.0)), float(body.get("vy", 0.0)), float(body.get("wz", 0.0))
            except (TypeError, ValueError):
                return self._send_json({"ok": False, "error": "teleop 参数无效"}, 400)
            rt.set_teleop(vx, vy, wz)
            return self._send_json({"ok": True, "teleop_active": rt.teleop_command() is not None})
        if path == "/api/sensor/scan":
            ranges = body.get("ranges")
            if not isinstance(ranges, list) or not ranges:
                return self._send_json({"ok": False, "error": "缺少 ranges"}, 400)
            try:
                seq = rt.update_scan(
                    ranges,
                    float(body.get("angle_min", -math.pi)),
                    body.get("angle_increment"),
                    float(body.get("range_max", 6.0)),
                    str(body.get("source", "lidar")),
                )
            except (TypeError, ValueError) as exc:
                return self._send_json({"ok": False, "error": str(exc)}, 400)
            return self._send_json({"ok": True, "seq": seq})
        if path == "/api/sensor/cloud":
            raw = body.get("points_b64")
            if raw:
                try:
                    pts = np.frombuffer(base64.b64decode(raw), dtype="<f4").reshape(-1, 3)
                except Exception:
                    return self._send_json({"ok": False, "error": "points_b64 不是 float32 N×3"}, 400)
            else:
                pts = body.get("points")
            try:
                seq = rt.update_cloud(pts, frame=str(body.get("frame", "base_link")),
                                      source=str(body.get("source", "lidar")))
            except (TypeError, ValueError) as exc:
                return self._send_json({"ok": False, "error": str(exc)}, 400)
            return self._send_json({"ok": True, "seq": seq, "count": int(len(pts))})
        if path == "/api/mapping/save":
            payload, code = rt.mapping.save(str(body.get("name", "mapped_map")))
            if payload.get("ok") and payload.get("saved_to"):
                try:
                    rt.reload_map(payload["saved_to"], allow_goto=True)
                    payload["map_version"] = rt.map_version
                    payload["map_name"] = rt.map_name
                    payload["message"] = (f"已保存 {payload.get('name', '')} 并切换到新地图；"
                                          "标定/导航模式立即可用，无需重启")
                except Exception as exc:
                    payload["switch_error"] = str(exc)
                    payload["message"] = f"已保存，但切换到新地图失败：{exc}"
            return self._send_json(payload, code)
        if path == "/api/mapping/clear":
            payload, code = rt.mapping.clear()
            return self._send_json(payload, code)
        if path == "/api/shutdown":
            rt.running = False
            return self._send_json({"ok": True})
        if path.startswith("/api/annotate/"):
            return self._annotate(path.rsplit("/", 1)[-1], body)
        return self._send_json({"ok": False, "error": "未知接口"}, 404)

    def _annotate(self, action: str, body: dict) -> None:
        rt = self.runtime
        session = rt.session
        try:
            if action == "add":
                z = body.get("z")
                if z is None:
                    z = rt.active_map3d().ground_z_at(float(body["x"]), float(body["y"]))
                payload, code = session.add(float(body["x"]), float(body["y"]),
                                            z=z, yaw=body.get("yaw", 0.0))
            elif action == "set_pose":
                payload, code = session.set_pose(str(body.get("name", "")),
                                                 body.get("z"), body.get("yaw"))
            elif action == "capture":
                with rt.lock:
                    pose = dict(rt.latest.get("pose") or {})
                if not pose:
                    return self._send_json({"ok": False, "message": "还没有位姿数据"}, 409)
                x, y = float(pose.get("x", 0.0)), float(pose.get("y", 0.0))
                yaw = float(pose.get("yaw", 0.0))
                z = rt.active_map3d().ground_z_at(x, y)
                payload, code = session.add(x, y, z=z, yaw=yaw)
            elif action == "set_label":
                payload, code = session.set_label(str(body.get("name", "")), str(body.get("label", "")))
            elif action == "undo":
                payload, code = session.undo()
            elif action == "clear":
                payload, code = session.clear()
            elif action == "save":
                payload, code = session.save()
            elif action == "reload":
                payload, code = session.reload_saved()
            else:
                return self._send_json({"ok": False, "message": "未知标定操作"}, 404)
        except ValueError as exc:
            return self._send_json({"ok": False, "message": str(exc)}, 400)
        except (KeyError, TypeError) as exc:
            return self._send_json({"ok": False, "message": f"缺少字段 {exc}"}, 400)
        if payload.get("ok"):
            rt.sync_store()
        return self._send_json(payload, code)


class PatrolServer:
    def __init__(self, runtime: PatrolRuntime, host: str = "0.0.0.0", port: int = 8765):
        self.runtime = runtime
        handler = type("BoundHandler", (_Handler,), {"runtime": runtime})
        self.httpd = ThreadingHTTPServer((host, port), handler)
        self.httpd.daemon_threads = True
        self.host = host
        self.port = self.httpd.server_address[1]
        self._thread = threading.Thread(target=self.httpd.serve_forever, kwargs={"poll_interval": 0.2},
                                        name="patrol-http", daemon=True)

    def start(self) -> None:
        self._thread.start()

    def shutdown(self) -> None:
        self.runtime.running = False
        try:
            self.httpd.shutdown()
        except Exception:
            pass
        self.httpd.server_close()
