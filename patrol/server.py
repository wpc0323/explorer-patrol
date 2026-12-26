"""LAN HTTP server: one merged page (control + annotation) and its JSON APIs."""
from __future__ import annotations

import base64
import json
import mimetypes
import threading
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
    TURN_THRESHOLD_DEG,
    WEB_DIR,
)
from .gridmap import OccupancyMap
from .navigator import Navigator
from .waypoints import WaypointStore


class PatrolRuntime:
    """Shared state between the simulation loop and HTTP handlers."""

    def __init__(self, omap: OccupancyMap, session: AnnotationSession, nav: Navigator):
        self.omap = omap
        self.session = session
        # The store is rebuilt from the annotation draft after every mutation, so
        # navigation (goto_waypoint / /api/state) always sees exactly what is on screen.
        self.store = WaypointStore(session.as_waypoints(), loop=session.loop)
        self.nav = nav
        self.lock = threading.RLock()
        self.latest: dict = {"sim_time": 0.0, "pose": {"x": 0.0, "y": 0.0, "yaw": 0.0},
                             "velocity": {"vx": 0.0, "vy": 0.0},
                             "obstacles": [], "fov": None}
        self.running = True
        self._map_payload = self._build_map_payload()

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
        return dict(self._map_payload)

    def sync_store(self) -> None:
        with self.lock:
            self.store = WaypointStore(self.session.as_waypoints(), loop=self.session.loop)

    def state_payload(self) -> dict:
        with self.lock:
            base = dict(self.latest)
            waypoints = self.store.to_dict()
        nav = self.nav.snapshot()
        return {**base, "nav": nav, "waypoints": waypoints}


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
        if length > 1_000_000:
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
            if ".." in name or "/" in name or "\\" in name:
                return self._send_bytes(b"bad path", "text/plain", 400)
            f = WEB_DIR / name
            if not f.is_file():
                return self._send_bytes(b"not found", "text/plain", 404)
            ctype = mimetypes.guess_type(str(f))[0] or "application/octet-stream"
            if ctype.startswith("text/") or ctype in ("application/javascript",):
                ctype += "; charset=utf-8"
            return self._send_bytes(f.read_bytes(), ctype)
        if path == "/api/map":
            return self._send_json(rt.map_payload())
        if path == "/api/state":
            return self._send_json(rt.state_payload())
        if path == "/api/annotate/state":
            return self._send_json(rt.session.payload(message="ready"))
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
        session = rt.session
        try:
            if action == "add":
                payload, code = session.add(float(body["x"]), float(body["y"]))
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
