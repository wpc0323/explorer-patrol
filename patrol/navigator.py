"""Waypoint / arbitrary-point navigation for the holonomic-turning quadruped.

The navigator owns the mission state machine and writes body-frame velocity
commands to the robot at 50 Hz. It is thread-safe: the HTTP server queues
requests (goto / stop) that the simulation thread picks up on its next tick.
"""
from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

from .config import ARRIVE_RADIUS, DEFAULT_SPEED, PATH_PADDING, ROBOT_RADIUS
from .gridmap import OccupancyMap
from .waypoints import Waypoint

# ---- command calibration of the official ONNX policy (measured in sim) ----
TURN_CMD = 0.60          # |wz| command used when rotating (gives ~0.55 rad/s)
TURN_MIN_ERR = 0.45      # legacy threshold (kept for compatibility with old configs)
SPIN_ERR = 0.95          # only spin in place for big heading errors (~54 deg), else curve smoothly
TURN_DRIVE_ERR = 0.16    # heading error above which we steer while walking
STEER_CMD = 0.40         # |wz| command while walking with a heading error
SPEED_SLOPE = 0.92       # measured ground speed ~= 0.92 * cmd - 0.13
SPEED_OFFSET = 0.13
MAX_FORWARD_CMD = 0.62


def wrap_angle(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def _dist_point_polyline(px: float, py: float, pts: List[Tuple[float, float]]) -> float:
    """Shortest distance from a point to a polyline."""
    if not pts:
        return float("inf")
    if len(pts) == 1:
        return math.hypot(px - pts[0][0], py - pts[0][1])
    best = float("inf")
    for (ax, ay), (bx, by) in zip(pts[:-1], pts[1:]):
        abx, aby = bx - ax, by - ay
        l2 = abx * abx + aby * aby
        t = 0.0 if l2 < 1e-12 else max(0.0, min(1.0, ((px - ax) * abx + (py - ay) * aby) / l2))
        cx, cy = ax + abx * t, ay + aby * t
        best = min(best, math.hypot(px - cx, py - cy))
    return best


def speed_to_cmd(v: float) -> float:
    return max(0.0, min(MAX_FORWARD_CMD, (v + SPEED_OFFSET) / SPEED_SLOPE))


def cmd_to_speed(c: float) -> float:
    return max(0.0, SPEED_SLOPE * c - SPEED_OFFSET)


@dataclass
class Target:
    kind: str          # "point" | "waypoint"
    x: float
    y: float
    name: Optional[str] = None
    label: Optional[str] = None
    z: float = 0.0
    yaw: float = 0.0

    def to_dict(self) -> dict:
        return {"kind": self.kind, "x": round(self.x, 3), "y": round(self.y, 3),
                "z": round(float(self.z), 3), "yaw": round(float(self.yaw), 4),
                "name": self.name, "label": self.label}


class Navigator:
    def __init__(self, omap: OccupancyMap, radius: float = ROBOT_RADIUS,
                 extra: float = PATH_PADDING, speed: float = DEFAULT_SPEED,
                 arrive_radius: float = ARRIVE_RADIUS, obstacle_stop_dist: float = 0.85,
                 guard=None, detour_circle_r: float = 0.78, path_block_dist: float = 0.72,
                 detour_replan_interval: float = 0.7, goto_enabled: bool = True,
                 real_units: bool = False, turn_cmd: Optional[float] = None,
                 steer_cmd: Optional[float] = None, map3d=None,
                 max_slope_deg: float = 30.0, max_step_m: float = 0.16,
                 min_ceiling_m: float = 0.55):
        self.omap = omap
        self.radius = radius
        self.extra = extra
        self.speed = speed
        self.arrive_radius = arrive_radius
        self.obstacle_stop_dist = obstacle_stop_dist
        # detour planning around tracked dynamic obstacles
        self.detour_circle_r = detour_circle_r
        # hard stop distance for a dynamic obstacle that gets too close: inside the
        # detour disc we cannot plan around it, so we stop and wait instead
        self.hard_stop_dist = max(obstacle_stop_dist * 0.72, detour_circle_r)
        self.path_block_dist = path_block_dist
        self.detour_replan_interval = detour_replan_interval
        # optional predictive rollout safety guard (patrol.safety.QuadrupedSafetyGuard)
        self.guard = guard
        self.goto_enabled = bool(goto_enabled)
        # optional 2.5D terrain map: when present, planning uses slope / step / free-height
        # constraints from the height map and the controller slows down on slopes.
        self.map3d = map3d
        self.max_slope_deg = float(max_slope_deg)
        self.max_step_m = float(max_step_m)
        self.min_ceiling_m = float(min_ceiling_m)
        self._terrain_cache = None
        self._terrain_key = None
        # real_units=True: commands are physical m/s & rad/s (real-robot backend);
        # False: commands are calibrated for the MuJoCo ONNX policy.
        self.real_units = bool(real_units)
        if real_units:
            self.turn_cmd = 0.50 if turn_cmd is None else float(turn_cmd)
            self.steer_cmd = 0.35 if steer_cmd is None else float(steer_cmd)
        else:
            self.turn_cmd = TURN_CMD if turn_cmd is None else float(turn_cmd)
            self.steer_cmd = STEER_CMD if steer_cmd is None else float(steer_cmd)

        self._lock = threading.RLock()
        self._pending: Optional[Dict] = None   # {"type": "goto"|"stop", ...}
        self.revision = 0

        # shared state (written by sim thread, read by web thread)
        self.pose: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.status = "idle"
        self.message = "等待指令"
        self.target: Optional[Target] = None
        self.path: List[Tuple[float, float]] = []
        self.path_index = 0
        self.last_result: Optional[dict] = None
        self.history: List[dict] = []

        # sim-thread only state
        self._mission_active = False
        self._mission_started = 0.0
        self._waiting_obstacle = False
        self._replans = 0
        self._progress = 0.0
        self._last_cmd = (0.0, 0.0, 0.0)
        self._detour_active = False
        self._detour_sig = None
        self._last_detour_t = -1e9
        self._guard_base = 0
        # patrol mission queue (our own loop-patrol mode: visit targets in order, optionally looping)
        self._queue: List[Target] = []
        self._queue_index = 0
        self._queue_loop = False
        self._mission_id = 0
        self._cycles = 0
        self._completed_legs = 0
        self._leg_started = 0.0

    def _guard_events(self) -> int:
        if self.guard is None:
            return 0
        return int(self.guard.events - self._guard_base)

    def _send_command(self, robot, cmd: Tuple[float, float, float]) -> None:
        vx, vy, wz = cmd
        if self.guard is not None:
            vx, vy, wz = self.guard.approve(vx, vy, wz)
        robot.set_command(vx, vy, wz)

    # ------------------------------------------------------------ web API side
    def _reject_goto(self, target: Target) -> None:
        reason = "真机模式默认禁用自动前往（请先用建图模式手动遥控，确认地图与真实场地一致后加 --allow-goto 开启）"
        self.status = "failed"
        self.message = reason
        self.target = target
        self.path = []
        self._mission_active = False
        self._detour_active = False
        self.last_result = {"ok": False, "reason": reason, "target": target.to_dict()}
        self.history.append({"time": time.strftime("%H:%M:%S"), "event": "failed", "detail": reason})
        self._queue = []
        self._queue_index = 0
        self._queue_loop = False

    def request_mission(self, waypoints: List[Waypoint], loop: bool = False) -> int:
        """Queue an ordered patrol mission over waypoints; loop=True cycles forever until stop."""
        with self._lock:
            self.revision += 1
            if not waypoints:
                self._reject_goto(Target(kind="point", x=0.0, y=0.0))
                return self.revision
            targets = [Target(kind="waypoint", x=float(w.x), y=float(w.y), name=w.name, label=w.label,
                              z=float(getattr(w, "z", 0.0)), yaw=float(getattr(w, "yaw", 0.0)))
                       for w in waypoints]
            if not self.goto_enabled:
                self._reject_goto(targets[0])
                return self.revision
            self._pending = {"type": "mission", "targets": targets, "loop": bool(loop)}
            return self.revision

    def request_goto_point(self, x: float, y: float, z: float = 0.0, yaw: float = 0.0) -> int:
        with self._lock:
            self.revision += 1
            if not self.goto_enabled:
                self._reject_goto(Target(kind="point", x=float(x), y=float(y), z=float(z), yaw=float(yaw)))
                return self.revision
            self._pending = {"type": "goto", "kind": "point", "x": float(x), "y": float(y),
                             "z": float(z), "yaw": float(yaw)}
            return self.revision

    def request_goto_waypoint(self, wp: Waypoint) -> int:
        wz = float(getattr(wp, "z", 0.0))
        wyaw = float(getattr(wp, "yaw", 0.0))
        with self._lock:
            self.revision += 1
            if not self.goto_enabled:
                self._reject_goto(Target(kind="waypoint", x=float(wp.x), y=float(wp.y),
                                          name=wp.name, label=wp.label, z=wz, yaw=wyaw))
                return self.revision
            self._pending = {"type": "goto", "kind": "waypoint", "x": float(wp.x), "y": float(wp.y),
                             "name": wp.name, "label": wp.label, "z": wz, "yaw": wyaw}
            return self.revision

    def request_stop(self) -> int:
        with self._lock:
            self.revision += 1
            self._pending = {"type": "stop"}
            return self.revision

    def rebind_map(self, omap: OccupancyMap, goto_enabled: Optional[bool] = None,
                   map3d=None) -> None:
        """Hot-swap the occupancy map (e.g. right after saving a freshly built map)."""
        with self._lock:
            self.omap = omap
            if map3d is not None:
                self.map3d = map3d
            self._terrain_cache = None
            self._terrain_key = None
            if goto_enabled is not None:
                self.goto_enabled = bool(goto_enabled)
            self._pending = None
            self._mission_active = False
            self._waiting_obstacle = False
            self._detour_active = False
            self._detour_sig = None
            self._last_detour_t = -1e9
            self._queue = []
            self._queue_index = 0
            self._queue_loop = False
            self._cycles = 0
            self._completed_legs = 0
            self.target = None
            self.path = []
            self.path_index = 0
            self._progress = 0.0
            self._replans = 0
            self.last_result = None
            self.status = "idle"
            self.message = "已切换到新地图，可重新选择目标"
            self.history.append({"time": time.strftime("%H:%M:%S"), "event": "map_switched",
                                 "detail": "已切换到新地图"})

    def snapshot(self) -> dict:
        with self._lock:
            path3d = []
            for p in self.path:
                z = 0.0
                if self.map3d is not None:
                    try:
                        z = float(self.map3d.ground_z_at(p[0], p[1]))
                    except Exception:
                        z = 0.0
                path3d.append([round(p[0], 3), round(p[1], 3), round(z, 3)])
            return {
                "status": self.status,
                "message": self.message,
                "revision": self.revision,
                "target": self.target.to_dict() if self.target else None,
                "path": [[round(p[0], 3), round(p[1], 3)] for p in self.path],
                "path3d": path3d,
                "path_index": self.path_index,
                "last_result": self.last_result,
                "guard_events": self._guard_events(),
                "detour": self._detour_active,
                "mission": self._mission_snapshot(),
                "history": list(self.history[-8:]),
                "pose": {"x": round(self.pose[0], 3), "y": round(self.pose[1], 3),
                         "yaw": round(self.pose[2], 4)},
                "terrain": {"has_map3d": self.map3d is not None,
                            "max_slope_deg": self.max_slope_deg,
                            "max_step_m": self.max_step_m,
                            "min_ceiling_m": self.min_ceiling_m},
            }

    def _mission_snapshot(self) -> Optional[dict]:
        with self._lock:
            if not self._queue:
                return None
            return {
                "id": self._mission_id,
                "loop": self._queue_loop,
                "active": self._mission_active,
                "index": self._queue_index,
                "total": len(self._queue),
                "cycles": self._cycles,
                "completed_legs": self._completed_legs,
                "names": [t.name or f"({t.x:.2f},{t.y:.2f})" for t in self._queue],
                "targets": [self._target_text(t) for t in self._queue],
            }

    def set_pose_from_robot(self, robot) -> None:
        with self._lock:
            self.pose = robot.pose()

    # ------------------------------------------------------------ planning
    def _terrain_map(self):
        """Terrain-aware occupancy grid derived from the 3D height map (cached)."""
        m3 = self.map3d
        if m3 is None:
            return None
        try:
            key = (id(m3), int(m3.z_count.sum()), int(len(m3._vox)))
            if self._terrain_cache is None or self._terrain_key != key:
                self._terrain_cache = m3.to_occupancy(self.max_slope_deg, self.max_step_m,
                                                      self.min_ceiling_m)
                self._terrain_key = key
            tm = self._terrain_cache
            free_n = int(((~tm.occ) & (~tm.unknown)).sum())
            if free_n < 40:
                return None
            return tm
        except Exception:
            return None

    def _planner_map(self):
        tm = self._terrain_map()
        return tm if tm is not None else self.omap

    def plan(self, start: Tuple[float, float], goal: Tuple[float, float],
             avoid=()) -> Optional[List[Tuple[float, float]]]:
        pm = self._planner_map()
        path = pm.astar(start, goal, radius=self.radius, extra=self.extra, avoid=avoid)
        if path is None and self.extra > 0:
            path = pm.astar(start, goal, radius=self.radius, extra=0.0, avoid=avoid)
        if path is None and pm is not self.omap:
            path = self.omap.astar(start, goal, radius=self.radius, extra=self.extra, avoid=avoid)
            if path is None and self.extra > 0:
                path = self.omap.astar(start, goal, radius=self.radius, extra=0.0, avoid=avoid)
            pm = self.omap
        if path is not None and not avoid:
            path = pm.smooth_path(path, radius=self.radius, extra=self.extra)
        return path

    def _obstacles_near_path(self, obstacles: List[dict], pose, path) -> bool:
        """True if any tracked obstacle is closer than path_block_dist to the remaining path."""
        pts = [(pose[0], pose[1])]
        if path and len(path) >= 2:
            pts += [tuple(p) for p in path[max(0, int(self.path_index)):]]
            if len(pts) == 1:
                pts.append(tuple(path[-1]))
        else:
            pts.append((self.target.x, self.target.y))
        for ob in obstacles:
            if _dist_point_polyline(ob["x"], ob["y"], pts) < self.path_block_dist:
                return True
        return False

    def _accept_request(self, robot) -> None:
        with self._lock:
            req = self._pending
            self._pending = None
        if req is None:
            return
        if req["type"] == "stop":
            self._abort("stopped", "已立即停止")
            robot.stop()
            return
        if req["type"] == "mission":
            targets = req["targets"]
            with self._lock:
                self._mission_id += 1
                self._queue = list(targets)
                self._queue_index = 0
                self._queue_loop = bool(req.get("loop", False))
                self._cycles = 0
                self._completed_legs = 0
            self._start_leg(robot, targets[0], new_mission=True)
            return
        target = Target(kind=req["kind"], x=req["x"], y=req["y"], name=req.get("name"), label=req.get("label"),
                        z=float(req.get("z", 0.0)), yaw=float(req.get("yaw", 0.0)))
        with self._lock:
            self._mission_id += 1
            self._queue = [target]
            self._queue_index = 0
            self._queue_loop = False
            self._cycles = 0
            self._completed_legs = 0
        self._start_leg(robot, target, new_mission=True)

    def _start_leg(self, robot, target: Target, new_mission: bool) -> bool:
        """Snap + plan a leg to target and make it the active target."""
        pose = robot.pose()
        pm = self._planner_map()
        snapped = pm.snap_to_free(target.x, target.y, radius=self.radius, extra=self.extra, max_dist_m=0.35)
        if snapped is None:
            snapped = pm.snap_to_free(target.x, target.y, radius=self.radius, extra=0.0, max_dist_m=0.35)
        if snapped is None and pm is not self.omap:
            snapped = self.omap.snap_to_free(target.x, target.y, radius=self.radius, extra=self.extra, max_dist_m=0.35)
            if snapped is None:
                snapped = self.omap.snap_to_free(target.x, target.y, radius=self.radius, extra=0.0, max_dist_m=0.35)
        if snapped is None:
            self._fail(target, "目标点不可通行（离障碍物太近）")
            return False
        target.x, target.y = snapped
        path = self.plan((pose[0], pose[1]), (target.x, target.y))
        if path is None:
            self._fail(target, "目标不可达（A* 找不到安全路径）")
            return False
        with self._lock:
            self.target = target
            self.path = path
            self.path_index = 0
            self._progress = 0.0
            self.status = "running"
            self.message = self._leg_message(target)
            self._mission_active = True
            self._leg_started = robot.sim_time
            self._waiting_obstacle = False
            self._replans = 0
            self._detour_active = False
            self._detour_sig = None
            self._last_detour_t = -1e9
            if new_mission:
                self._mission_started = robot.sim_time
                self._guard_base = self.guard.events if self.guard is not None else 0
        return True

    def _leg_message(self, target: Target) -> str:
        if len(self._queue) > 1:
            tag = "循环巡检" if self._queue_loop else "巡检"
            return f"{tag} {self._queue_index + 1}/{len(self._queue)}：前往 {self._target_text(target)}"
        return f"前往 {self._target_text(target)}"

    def _on_arrived(self, robot, dist_goal: float) -> None:
        """Handle arrival at the current leg target; advance the mission queue or finish."""
        next_target: Optional[Target] = None
        with self._lock:
            leg_elapsed = robot.sim_time - self._leg_started
            last_target = self.target
            leg_result = {
                "ok": True,
                "target": last_target.to_dict(),
                "final_error_m": round(dist_goal, 3),
                "elapsed_s": round(leg_elapsed, 1),
                "replans": self._replans,
                "safety_guard_events": self._guard_events(),
            }
            self.last_result = leg_result
            self.history.append({"time": time.strftime("%H:%M:%S"), "event": "arrived",
                                 "detail": f"{self._target_text(last_target)} 误差 {dist_goal:.2f} m"})
            self._completed_legs += 1
            if self._queue:
                if self._queue_index + 1 < len(self._queue):
                    self._queue_index += 1
                    next_target = self._queue[self._queue_index]
                elif self._queue_loop:
                    self._queue_index = 0
                    self._cycles += 1
                    next_target = self._queue[0]
            if next_target is None:
                result = dict(leg_result)
                result["n_targets"] = max(1, len(self._queue))
                result["completed_legs"] = self._completed_legs
                result["cycles"] = self._cycles
                self.last_result = result
                self.status = "arrived"
                if len(self._queue) > 1:
                    self.message = (f"巡检完成：{len(self._queue)} 个点 · {self._completed_legs} 段"
                                    f" · {self._cycles} 轮")
                else:
                    self.message = f"已到达 {self._target_text(last_target)}（误差 {dist_goal:.2f} m）"
                self._mission_active = False
                self.path = []
        if next_target is not None:
            self._start_leg(robot, next_target, new_mission=False)

    def _target_text(self, t: Target) -> str:
        if t.label and t.label != t.name:
            return f"{t.name}「{t.label}」"
        if t.name:
            return t.name
        return f"({t.x:.2f}, {t.y:.2f})"

    def _fail(self, target: Target, reason: str) -> None:
        with self._lock:
            self.status = "failed"
            self.message = reason
            self.target = target
            self.path = []
            self._mission_active = False
            self._queue = []
            self._queue_index = 0
            self._queue_loop = False
            self.last_result = {"ok": False, "reason": reason, "target": target.to_dict()}
            self.history.append({"time": time.strftime("%H:%M:%S"), "event": "failed", "detail": reason})

    def _abort(self, status: str, message: str) -> None:
        with self._lock:
            self.status = status
            self.message = message
            self._mission_active = False
            self._waiting_obstacle = False
            self._detour_active = False
            self._detour_sig = None
            self._queue = []
            self._queue_index = 0
            self._queue_loop = False

    # ------------------------------------------------------------ sim thread tick
    def update(self, robot, obstacles: List[dict], dt: float) -> None:
        self._accept_request(robot)
        pose = robot.pose()
        with self._lock:
            self.pose = pose
            if not self._mission_active or self.target is None:
                robot.stop()
                return

        tx, ty = self.target.x, self.target.y
        dx, dy = tx - pose[0], ty - pose[1]
        dist_goal = math.hypot(dx, dy)

        # ---- arrival ----
        if dist_goal < self.arrive_radius:
            robot.stop()
            self._on_arrived(robot, dist_goal)
            return

        # ---- dynamic obstacle handling: detour if possible, hard-stop if too close ----
        nearest = None
        for ob in obstacles:
            d = math.hypot(ob["x"] - pose[0], ob["y"] - pose[1])
            if nearest is None or d < nearest:
                nearest = d
        if nearest is not None and nearest < self.hard_stop_dist:
            robot.stop()
            with self._lock:
                if not self._waiting_obstacle:
                    self._waiting_obstacle = True
                    self.history.append({"time": time.strftime("%H:%M:%S"), "event": "wait_obstacle",
                                         "detail": f"动态障碍距离 {nearest:.2f} m，暂停等待"})
                self.status = "avoiding"
                self.message = f"检测到动态障碍（{nearest:.2f} m），停车等待"
            return

        if obstacles and self._obstacles_near_path(obstacles, pose, self.path):
            now = robot.sim_time
            sig = tuple(sorted((round(ob["x"], 1), round(ob["y"], 1)) for ob in obstacles))
            need_plan = (not self._detour_active) or sig != self._detour_sig or \
                        (now - self._last_detour_t >= self.detour_replan_interval)
            if need_plan:
                circles = [(ob["x"], ob["y"], self.detour_circle_r) for ob in obstacles]
                detour = self.plan((pose[0], pose[1]), (tx, ty), avoid=circles)
                self._last_detour_t = now
                self._detour_sig = sig
                if detour is not None and len(detour) >= 2:
                    first_detour = not self._detour_active
                    with self._lock:
                        self.path = detour
                        self.path_index = 0
                        self._progress = 0.0
                        self._detour_active = True
                        self._waiting_obstacle = False
                        self.status = "avoiding"
                        self.message = f"检测到动态障碍，绕行前往 {self._target_text(self.target)}"
                        if first_detour:
                            self.history.append({"time": time.strftime("%H:%M:%S"), "event": "detour",
                                                 "detail": f"动态障碍挡路，重新规划绕行路径（{len(detour)} 航点）"})
                else:
                    robot.stop()
                    with self._lock:
                        if self._detour_active or not self._waiting_obstacle:
                            self.history.append({"time": time.strftime("%H:%M:%S"), "event": "wait_obstacle",
                                                 "detail": "动态障碍阻挡且无法绕行，停车等待"})
                        self._detour_active = False
                        self._waiting_obstacle = True
                        self.status = "avoiding"
                        self.message = "动态障碍阻挡且无法绕行，停车等待"
                    return
        else:
            if self._detour_active or self._waiting_obstacle:
                # obstacle no longer interferes: go back to the direct route
                path = self.plan((pose[0], pose[1]), (tx, ty))
                with self._lock:
                    self._detour_active = False
                    self._waiting_obstacle = False
                    if path is not None and len(path) >= 2:
                        self.path = path
                        self.path_index = 0
                        self._progress = 0.0
                    self.status = "running"
                    self.message = f"障碍已离开，继续前往 {self._target_text(self.target)}"

        # ---- static clearance guard ----
        clearance = self.omap.clearance_at(pose[0], pose[1])
        if clearance < self.radius * 0.75:
            robot.stop()
            if self._replans < 4:
                path = self.plan((pose[0], pose[1]), (tx, ty))
                if path is not None:
                    with self._lock:
                        self.path = path
                        self.path_index = 0
                        self._progress = 0.0
                        self._replans += 1
                        self._detour_active = False
                        self._detour_sig = None
                        self.status = "running"
                        self.message = f"偏离安全区，重新规划（第 {self._replans} 次）"
                    return
            self._fail(self.target, "偏离安全区域且无法重新规划")
            return

        # ---- pure-pursuit path following ----
        path = self.path
        if len(path) < 2:
            path = self.plan((pose[0], pose[1]), (tx, ty)) or []
            with self._lock:
                self.path = path
                self.path_index = 0
                self._progress = 0.0
        if len(path) < 2:
            robot.stop()
            return

        # project current pose onto the polyline near the current progress
        cum = [0.0]
        for i in range(len(path) - 1):
            cum.append(cum[-1] + math.hypot(path[i + 1][0] - path[i][0], path[i + 1][1] - path[i][1]))
        total = cum[-1]
        hint = max(0, min(int(self.path_index), len(path) - 2))
        best = None
        for i in range(max(0, hint - 1), len(path) - 1):
            ax, ay = path[i]
            bx, by = path[i + 1]
            abx, aby = bx - ax, by - ay
            l2 = abx * abx + aby * aby
            t = 0.0 if l2 < 1e-9 else max(0.0, min(1.0, ((pose[0] - ax) * abx + (pose[1] - ay) * aby) / l2))
            px, py = ax + abx * t, ay + aby * t
            d = math.hypot(pose[0] - px, pose[1] - py)
            if best is None or d < best[0]:
                best = (d, i, t, cum[i] + t * math.sqrt(l2))
        _, seg_i, _, s_proj = best
        progress = min(total, max(float(getattr(self, "_progress", 0.0)), s_proj))
        with self._lock:
            self.path_index = seg_i
            self._progress = progress

        # lookahead point at progress + adaptive distance (dense smoothed path -> no staircase)
        lookahead = min(0.75, 0.45 + 0.45 * max(0.0, min(self.speed, 0.5)))
        s_look = min(total, progress + lookahead)
        look = path[-1]
        for i in range(len(path) - 1):
            if cum[i] <= s_look <= cum[i + 1]:
                seg_len = cum[i + 1] - cum[i]
                u = 0.0 if seg_len < 1e-9 else (s_look - cum[i]) / seg_len
                look = (path[i][0] + (path[i + 1][0] - path[i][0]) * u,
                        path[i][1] + (path[i + 1][1] - path[i][1]) * u)
                break
        lx, ly = look
        heading = math.atan2(ly - pose[1], lx - pose[0])
        err = wrap_angle(heading - pose[2])

        if abs(err) > SPIN_ERR:
            # only spin in place for big heading errors; moderate errors are handled by
            # continuous steering below so the robot curves through corners instead of
            # repeatedly stopping and restarting
            cmd = (0.0, 0.0, math.copysign(self.turn_cmd, err))
        else:
            # slow down near the goal a little, but never below the RL gait step threshold
            v = self.speed
            if dist_goal < 0.7:
                if self.real_units:
                    v = max(0.30, self.speed * 0.8)
                else:
                    v = max(0.22, self.speed * 0.7)
            att = 0.35 + 0.65 * max(0.0, math.cos(err))
            terrain_slow = 1.0
            if self.map3d is not None and not self.real_units:
                try:
                    z0 = float(self.map3d.ground_z_at(pose[0], pose[1]))
                    z1 = float(self.map3d.ground_z_at(lx, ly))
                    seg = math.hypot(lx - pose[0], ly - pose[1])
                    if seg > 0.05:
                        slope_deg = abs(math.degrees(math.atan2(z1 - z0, seg)))
                        if slope_deg > 8.0:
                            terrain_slow = max(0.5, 1.0 - (slope_deg - 8.0) / 50.0)
                except Exception:
                    terrain_slow = 1.0
            v_eff = v * terrain_slow
            if self.real_units and v >= 0.30:
                v_eff = max(0.30, v_eff)
            vx = (v_eff if self.real_units else speed_to_cmd(v_eff)) * att
            steer_limit = max(self.steer_cmd, self.turn_cmd * 0.75)
            wz = max(-steer_limit, min(steer_limit, 1.8 * err))
            if abs(err) < 0.02:
                wz = 0.0
            cmd = (vx, 0.0, wz)
        self._last_cmd = cmd
        self._send_command(robot, cmd)

        # simple per-leg timeout
        if robot.sim_time - self._leg_started > 150.0:
            robot.stop()
            self._fail(self.target, "导航超时（150 s）")
