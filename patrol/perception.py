"""Simulated depth-camera perception: rays -> non-map obstacles -> red dots with tracking.

Pipeline (mirrors what the real depth camera would feed us):
  1. cast horizontal rays inside the camera FOV from the depth-cam mount;
  2. ignore everything that belongs to the static map (walls, pillars, robot);
  3. cluster hits per dynamic obstacle and estimate its ground position;
  4. associate with existing tracks by nearest neighbour, stamp last_seen;
  5. tracks not seen for `memory_s` seconds disappear from the output.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, List, Tuple

import mujoco
import numpy as np

from .config import (
    CAM_HFOV_DEG,
    CAM_RANGE_M,
    CAM_N_RAYS,
    OBSTACLE_MEMORY_S,
    OBSTACLE_RADIUS_EST,
)


@dataclass
class Track:
    id: int
    x: float
    y: float
    last_seen: float
    first_seen: float
    hits: int = 1


class DepthCameraPerception:
    def __init__(self, hfov_deg: float = CAM_HFOV_DEG, range_m: float = CAM_RANGE_M,
                 n_rays: int = CAM_N_RAYS, memory_s: float = OBSTACLE_MEMORY_S,
                 radius_est: float = OBSTACLE_RADIUS_EST, match_dist: float = 0.6):
        self.hfov = math.radians(hfov_deg)
        self.range = range_m
        self.n_rays = n_rays
        self.memory_s = memory_s
        self.radius_est = radius_est
        self.match_dist = match_dist
        self.tracks: Dict[int, Track] = {}
        self._next_id = 1
        self._geomid = np.zeros(1, dtype=np.int32)
        self._ray_angles = np.linspace(-self.hfov / 2.0, self.hfov / 2.0, n_rays)

    def reset(self) -> None:
        self.tracks.clear()
        self._next_id = 1

    def _raycast(self, model: mujoco.MjModel, data: mujoco.MjData, robot,
                 cam_xy: Tuple[float, float], cam_z: float, yaw: float) -> Dict[str, List[Tuple[float, float, float]]]:
        """Return {obstacle_name: [(x, y, ray_dir_angle), ...]} for dynamic geoms hit by rays."""
        detections: Dict[str, List[Tuple[float, float, float]]] = {}
        pnt = np.array([cam_xy[0], cam_xy[1], cam_z], dtype=np.float64)
        for rel in self._ray_angles:
            ang = yaw + float(rel)
            vec = np.array([math.cos(ang), math.sin(ang), 0.0], dtype=np.float64)
            self._geomid[0] = -1
            dist = mujoco.mj_ray(model, data, pnt, vec, None, 1, robot.trunk_id, self._geomid)
            gid = int(self._geomid[0])
            if gid < 0 or dist < 0 or dist > self.range:
                continue
            name = robot.dyn_geom_ids.get(gid)
            if not name:
                continue  # static map / robot body: not a red dot
            hx, hy = cam_xy[0] + vec[0] * dist, cam_xy[1] + vec[1] * dist
            detections.setdefault(name, []).append((hx, hy, ang))
        return detections

    def sense(self, model: mujoco.MjModel, data: mujoco.MjData, robot,
              sim_time: float) -> List[dict]:
        cx, cy, cz = robot.camera_pose()
        yaw = robot.pose()[2]
        detections = self._raycast(model, data, robot, (cx, cy), cz, yaw)

        estimates: List[Tuple[str, float, float]] = []
        for name, hits in detections.items():
            if len(hits) < 1:
                continue
            # nearest return + approximate obstacle radius gives the centre along the
            # middle ray; this is how a depth cluster is localised in practice.
            d_min = min(math.hypot(h[0] - cx, h[1] - cy) for h in hits)
            ang = hits[len(hits) // 2][2]
            reach = d_min + self.radius_est
            ex = cx + math.cos(ang) * reach
            ey = cy + math.sin(ang) * reach
            estimates.append((name, ex, ey))

        # associate estimates with existing tracks (nearest neighbour)
        used_tracks = set()
        for _name, ex, ey in estimates:
            best_id, best_d = None, self.match_dist
            for tid, tr in self.tracks.items():
                if tid in used_tracks:
                    continue
                d = math.hypot(tr.x - ex, tr.y - ey)
                if d < best_d:
                    best_id, best_d = tid, d
            if best_id is None:
                tid = self._next_id
                self._next_id += 1
                self.tracks[tid] = Track(tid, ex, ey, sim_time, sim_time)
                best_id = tid
            else:
                tr = self.tracks[best_id]
                tr.x = 0.4 * tr.x + 0.6 * ex
                tr.y = 0.4 * tr.y + 0.6 * ey
                tr.last_seen = sim_time
                tr.hits += 1
            used_tracks.add(best_id)

        # drop stale tracks (object left the field of view / was occluded too long)
        expire = [tid for tid, tr in self.tracks.items() if sim_time - tr.last_seen > self.memory_s]
        for tid in expire:
            del self.tracks[tid]

        return self._public(sim_time)

    def _public(self, sim_time: float) -> List[dict]:
        out = []
        # display ids are compact 1..N (max id == number of visible red dots)
        for eid, tid in enumerate(sorted(self.tracks), start=1):
            tr = self.tracks[tid]
            age = max(0.0, sim_time - tr.last_seen)
            out.append({
                "id": eid,
                "x": round(tr.x, 3),
                "y": round(tr.y, 3),
                "age": round(age, 3),
                "fading": age > 0.12,
            })
        return out

    def fov(self, robot) -> dict:
        cx, cy, _ = robot.camera_pose()
        return {
            "x": round(cx, 3),
            "y": round(cy, 3),
            "yaw": round(robot.pose()[2], 4),
            "hfov_deg": round(math.degrees(self.hfov), 1),
            "range_m": self.range,
            "type": "depth_camera",
        }
