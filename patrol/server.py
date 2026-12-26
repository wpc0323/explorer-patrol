"""LAN HTTP server: two pages (annotate + control) and their JSON APIs."""
from __future__ import annotations

import json
import mimetypes
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Optional
from urllib.parse import urlparse

from .config import (
    CAM_HFOV_DEG,
    CAM_RANGE_M,
    OBSTACLE_MEMORY_S,
    ROBOT_RADIUS,
    SNAP_RADIUS,
    WEB_DIR,
)
from .gridmap import OccupancyMap
from .navigator import Navigator
from .waypoints import WaypointStore


class PatrolRuntime:
    """Shared state between the simulation loop and HTTP handlers."""

    def __init__(self, omap: OccupancyMap, store: WaypointStore, nav: Navigator,
                 waypoints_path: Path, default_waypoints_path: Optional[Path] = None):
        self.omap = omap
        self.store = store
        self.nav = nav
        self.waypoints_path = Path(waypoints_path)
        self.default_waypoints_path = default_waypoints_path
        self.lock = threading.RLock()
        self.latest: dict = {"sim_time": 0.0, "pose": {"x": 0.0, "y": 0.0, "yaw": 0.0},
                             "velocity": {"vx": 0.0, "vy": 0.0},
                             "obstacles": [], "fov": None}
        self.running = True
        self._png = omap.to_png()

    # ---------- called by the simulation loop ----------
    def publish(self, robot, tracks: list, fov: dict) -> None:
        vx, vy = robot.velocity_world()
        x, y, yaw = robot.pose()
        with self.lock:
            self.latest = {
                "sim_time": round(robot.sim_time, 2),
                "pose": {"x": round(x, 3), "y": round(y, 3), "yaw": round(yaw, 4)},
                "velocity": {"vx": round(vx, 3), "vy": round(vy, 3)},
                "obstacles": tracks,
                "fov": fov,
            }

    def map_meta(self) -> dict:
        return {
            "resolution": self.omap.resolution,
            "origin": [self.omap.origin[0], self.omap.origin[1]],
            "width": self.omap.width,
            "height": self.omap.height,
            "robot_radius": ROBOT_RADIUS,
            "snap_radius": SNAP_RADIUS,
            "camera": {"hfov_deg": CAM_HFOV_DEG, "range_m": CAM_RANGE_M,
                       "memory_s": OBSTACLE_MEMORY_S},
        }

    def state_payload(self) -> dict:
        with self.lock:
            base = dict(self.latest)
        nav = self.nav.snapshot()
        with self.lock:
            waypoints = self.store.to_dict()
        return {**base, "nav": nav, "waypoints": waypoints}


class _Handler(BaseHTTPRequestHandler):
    server_version = "ExplorerPatrol/0.1"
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

    def _read_json(self) -> dict:
        length = int(self.headers.get("Content-Length", "0") or 0)
        raw = self.rfile.read(length) if length > 0 else b"{}"
        return json.loads(raw.decode("utf-8") or "{}")

    def log_message(self, fmt: str, *args) -> None:  # keep the console quiet
        pass

    # ---------- GET ----------
    def do_GET(self) -> None:  # noqa: N802
        parsed = urlparse(self.path)
        path = parsed.path
        rt = self.runtime
        if path in ("/", "/index.html"):
            return self._send_bytes((WEB_DIR / "control.html").read_bytes(), "text/html; charset=utf-8")
        if path in ("/annotate", "/annotate.html"):
            return self._send_bytes((WEB_DIR / "annotate.html").read_bytes(), "text/html; charset=utf-8")
        if path.startswith("/static/"):
            name = path[len("/static/"):]
            if ".." in name or "/" in name or "\\" in name:
                return self._send_bytes(b"bad path", "text/plain", 400)
            f = WEB_DIR / name
            if not f.is_file():
                return self._send_bytes(b"not found", "text/plain", 404)
            ctype = mimetypes.guess_type(str(f))[0] or "application/octet-stream"
            if ctype.startswith("text/") or ctype in ("application/javascript",):
                ctype += "; charset=utf-8"
            return self._send_bytes(f.read_bytes(), ctype)
        if path == "/api/map.png":
            return self._send_bytes(rt._png, "image/png")
        if path == "/api/map":
            with rt.lock:
                verdict = rt.store.validate(rt.omap)
            return self._send_json({**rt.map_meta(), "waypoints": rt.store.to_dict(), "validation": verdict})
        if path == "/api/state":
            return self._send_json(rt.state_payload())
        if path == "/api/annotate/data":
            with rt.lock:
                verdict = rt.store.validate(rt.omap)
                payload = {**rt.map_meta(), "waypoints": rt.store.to_dict(), "validation": verdict,
                           "saved": rt.waypoints_path.exists()}
            return self._send_json(payload)
        return self._send_bytes(b"not found", "text/plain", 404)

    # ---------- POST ----------
    def do_POST(self) -> None:  # noqa: N802
        parsed = urlparse(self.path)
        path = parsed.path
        rt = self.runtime
        try:
            body = self._read_json()
        except Exception:
            return self._send_json({"ok": False, "error": "请求体不是合法 JSON"}, 400)

        if path == "/api/goto_point":
            try:
                x, y = float(body["x"]), float(body["y"])
            except (KeyError, TypeError, ValueError):
                return self._send_json({"ok": False, "error": "缺少坐标 x / y"}, 400)
            rev = rt.nav.request_goto_point(x, y)
            return self._send_json({"ok": True, "revision": rev})
        if path == "/api/goto_waypoint":
            name = str(body.get("name", ""))
            with rt.lock:
                wp = rt.store.find(name)
            if wp is None:
                return self._send_json({"ok": False, "error": f"未找到点位 {name}"}, 404)
            rev = rt.nav.request_goto_waypoint(wp)
            return self._send_json({"ok": True, "revision": rev})
        if path == "/api/stop":
            rev = rt.nav.request_stop()
            return self._send_json({"ok": True, "revision": rev})
        if path == "/api/shutdown":
            rt.running = False
            return self._send_json({"ok": True})
        if path.startswith("/api/annotate/"):
            return self._annotate(path.rsplit("/", 1)[-1], body)
        return self._send_json({"ok": False, "error": "未知接口"}, 404)

    def _annotate(self, action: str, body: dict) -> None:
        rt = self.runtime
        try:
            with rt.lock:
                if action == "add":
                    wp = rt.store.add(float(body["x"]), float(body["y"]), rt.omap, label=body.get("label"))
                    msg = f"已添加 {wp.name}"
                elif action == "update":
                    wp = rt.store.update(
                        str(body["name"]), label=body.get("label"), new_name=body.get("new_name"),
                        x=body.get("x"), y=body.get("y"), omap=rt.omap,
                    )
                    msg = f"已修改 {wp.name}"
                elif action == "delete":
                    rt.store.remove(str(body["name"]), omap=rt.omap)
                    wp = None
                    msg = f"已删除 {body['name']}"
                elif action == "save":
                    verdict = rt.store.validate(rt.omap)
                    if not verdict["ok"]:
                        return self._send_json({"ok": False, "error": "；".join(verdict["errors"]),
                                                "validation": verdict}, 409)
                    rt.store.save(rt.waypoints_path)
                    return self._send_json({"ok": True, "message": f"已保存到 {rt.waypoints_path.name}",
                                            "validation": verdict,
                                            "waypoints": rt.store.to_dict()})
                elif action == "reset":
                    if rt.default_waypoints_path is None or not rt.default_waypoints_path.exists():
                        return self._send_json({"ok": False, "error": "没有可重置的初始标定文件"}, 404)
                    rt.store = WaypointStore.load(rt.default_waypoints_path)
                    msg = "已恢复为上次保存的标定"
                    wp = None
                else:
                    return self._send_json({"ok": False, "error": "未知标定操作"}, 404)
                verdict = rt.store.validate(rt.omap)
                payload = {"ok": True, "message": msg, "waypoints": rt.store.to_dict(),
                           "validation": verdict, "changed": wp.name if wp else None}
            return self._send_json(payload)
        except ValueError as exc:
            return self._send_json({"ok": False, "error": str(exc)}, 400)
        except KeyError as exc:
            return self._send_json({"ok": False, "error": f"缺少字段 {exc}"}, 400)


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
