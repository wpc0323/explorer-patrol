"""Real quadruped backend on top of the official body SDK (dobot_quad, gRPC).

This is ONLY a hardware interface: it reads ``RobotClient.get_state()``
(``pos_body`` / ``ori_body`` / ``vel_body``) and sends short
``velocity_sequence`` chunks.  All mapping / annotation / A* / navigation / web
logic stays in our own project; the official navigation service (50052), its
maps and ROS stack are never touched.

Run it with the SDK venv on the robot Ubuntu::

    ~/wrc_sdk/venv/bin/python3 scripts/run_real.py --no-browser --read-only

Typical behaviour:
* initial SDK pose is subtracted so the robot starts at our map origin (0, 0, 0);
* a background thread polls the body state (~10 Hz) and executes the latest
  velocity command as blocking ``velocity_sequence`` chunks (~0.8 s each);
* the RL walk gait ignores tiny velocity commands (measured: vx=0.25 @ ratio 40
  moves ~1 cm/s, vx=0.35 @ ratio 60 ~0.12 m/s) and needs WALK state, so before
  moving we ensure ``walk()`` and lift small linear commands to ``min_linear``;
* if no fresh command arrives for ``cmd_timeout_s`` the thread sends a zero
  velocity chunk so the robot stands still;
* commands are clamped to safe speeds (vx ±0.35 m/s, vy ±0.30 m/s, wz ±0.6 rad/s).
"""
from __future__ import annotations

import math
import threading
import time
from typing import Tuple

import numpy as np

from .real_sensors import BASE_LINK_GROUND_Z, _rot_matrix


def _wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class RealQuadruped:
    def __init__(self, robot_addr: str = "192.168.5.2:50051", speed_ratio: int = 70,
                 chunk_s: float = 0.8, cmd_timeout_s: float = 0.6,
                 motion_enabled: bool = True, pose_offset: bool = True,
                 max_vx: float = 0.35, max_vy: float = 0.30, max_wz: float = 0.6,
                 min_linear: float = 0.30, enable_safety_ready: bool = True,
                 smooth: bool = True, substep_s: float = 0.1, ramp_frac: float = 0.4):
        from dobot_quad import RobotClient  # only the SDK venv on the robot provides this

        self.robot_addr = robot_addr
        self.speed_ratio = int(speed_ratio)
        self.chunk_s = float(chunk_s)
        self.cmd_timeout_s = float(cmd_timeout_s)
        self.motion_enabled = bool(motion_enabled)
        self.max_vx = float(max_vx)
        self.max_vy = float(max_vy)
        self.max_wz = float(max_wz)
        # RL walk only steps above a minimum speed; lift smaller translation commands
        self.min_linear = float(min_linear)
        self._last_walk_t = -1e9
        # smooth multi-segment velocity sequences (avoid stop/start jerks at chunk boundaries)
        self.smooth = bool(smooth)
        self.substep_s = max(0.05, float(substep_s))
        self.ramp_frac = max(0.1, min(1.0, float(ramp_frac)))
        self._last_applied = (0.0, 0.0, 0.0)

        self._lock = threading.RLock()
        self._client = RobotClient(robot_addr)
        if enable_safety_ready:
            fn = getattr(self._client, "enable_safety_ready", None)
            if callable(fn):
                try:
                    fn()
                except Exception:
                    pass

        self._pose_offset = bool(pose_offset)
        self._offset = (0.0, 0.0, 0.0)
        self._base_ground_z = float(BASE_LINK_GROUND_Z)
        self._z_offset = 0.0
        self._full_raw = None        # (x, y, z, roll, pitch, yaw) raw SDK pose for cloud transform
        self._cmd = (0.0, 0.0, 0.0)
        self._cmd_stamp = 0.0
        self._pose = (0.0, 0.0, 0.0)
        self._pose_z = 0.0
        self._vel_world = (0.0, 0.0)
        self._state_name = ""
        self._connected = False
        self.last_error = ""
        self._stop_evt = threading.Event()
        self._t0 = time.monotonic()

        # first read (also fixes the origin offset); raises if the robot is unreachable
        self._poll_state(init=True)
        self._thread = threading.Thread(target=self._loop, name="real-quad", daemon=True)
        self._thread.start()

    # ------------------------------------------------------------ state polling
    def _poll_state(self, init: bool = False) -> None:
        st = self._client.get_state()
        if not st.success:
            raise RuntimeError(f"get_state failed: {getattr(st, 'message', '')}")
        s = st.robot_state
        pos = [float(v) for v in s.pos_body]
        ori = [float(v) for v in s.ori_body]   # roll, pitch, yaw (rad)
        vel = [float(v) for v in s.vel_body]
        raw_x, raw_y, raw_yaw = pos[0], pos[1], ori[2]
        raw_z = float(pos[2]) if len(pos) >= 3 else 0.0
        roll = float(ori[0]) if len(ori) > 0 else 0.0
        pitch = float(ori[1]) if len(ori) > 1 else 0.0
        with self._lock:
            if init:
                self._offset = (raw_x, raw_y, raw_yaw) if self._pose_offset else (0.0, 0.0, 0.0)
                if self._pose_offset:
                    # world z origin = the ground point below the robot at startup:
                    # base_link ground is at z = BASE_LINK_GROUND_Z (-0.40 m)
                    r0 = _rot_matrix(roll, pitch, 0.0)
                    gv = r0 @ np.array([0.0, 0.0, self._base_ground_z])
                    self._z_offset = raw_z + float(gv[2])
                else:
                    self._z_offset = 0.0
            ox, oy, oyaw = self._offset
            x, y, yaw = raw_x - ox, raw_y - oy, _wrap(raw_yaw - oyaw)
            c, sn = math.cos(yaw), math.sin(yaw)
            vx, vy = vel[0], vel[1]
            self._pose = (x, y, yaw)
            self._pose_z = raw_z - self._z_offset
            self._full_raw = (raw_x, raw_y, raw_z, roll, pitch, raw_yaw)
            self._vel_world = (c * vx - sn * vy, sn * vx + c * vy)
            self._state_name = str(st.current_state)
            self._connected = True

    # ------------------------------------------------------------ worker thread
    def _loop(self) -> None:
        was_moving = False
        while not self._stop_evt.is_set():
            t0 = time.monotonic()
            try:
                self._poll_state()
            except Exception as exc:
                with self._lock:
                    self._connected = False
                self.last_error = str(exc)
            now = time.monotonic()
            with self._lock:
                cmd = self._cmd
                fresh = (now - self._cmd_stamp) <= self.cmd_timeout_s
            if not fresh:
                cmd = (0.0, 0.0, 0.0)
            vx, vy, wz = cmd
            active = abs(vx) > 1e-4 or abs(vy) > 1e-4 or abs(wz) > 1e-4
            if not self.motion_enabled:
                active = False
            try:
                if active:
                    self._ensure_walk()
                    self._send_chunk(vx, vy, wz, self.chunk_s)
                    was_moving = True
                elif was_moving:
                    self._send_chunk(0.0, 0.0, 0.0, 0.2)
                    was_moving = False
                else:
                    time.sleep(0.08)
            except Exception as exc:
                self.last_error = f"velocity_sequence: {exc}"
                if time.monotonic() - getattr(self, "_last_err_print", 0.0) > 2.0:
                    self._last_err_print = time.monotonic()
                    print(f"[real] motion error: {exc}", flush=True)
                time.sleep(0.2)
            if active and time.monotonic() - t0 < 0.05:
                time.sleep(0.05)
        # best effort stop on shutdown
        if was_moving and self.motion_enabled:
            try:
                self._send_chunk(0.0, 0.0, 0.0, 0.2)
            except Exception:
                pass
        try:
            self._client.close()
        except Exception:
            pass

    def _ensure_walk(self) -> None:
        """The walk gait needs the robot in WALK; switch once (throttled) if it is not."""
        if self._state_name == "WALK":
            return
        now = time.monotonic()
        if now - self._last_walk_t < 2.0:
            time.sleep(0.1)
            return
        self._last_walk_t = now
        walk_fn = getattr(self._client, "walk", None)
        if callable(walk_fn):
            try:
                walk_fn(show_progress=False)
                print(f"[real] 状态 {self._state_name or '?'} -> WALK 后开始行走", flush=True)
            except Exception as exc:
                self.last_error = f"walk: {exc}"
            time.sleep(0.2)

    def _shape_linear(self, vx: float, vy: float) -> Tuple[float, float]:
        """Lift a non-zero but too-slow translation command up to min_linear (keeps direction)."""
        mag = math.hypot(vx, vy)
        if mag <= 1e-6 or mag >= self.min_linear:
            return vx, vy
        k = self.min_linear / mag
        return (max(-self.max_vx, min(self.max_vx, vx * k)),
                max(-self.max_vy, min(self.max_vy, vy * k)))

    def _send_chunk(self, vx: float, vy: float, wz: float, duration: float) -> None:
        vx, vy = self._shape_linear(vx, vy)
        target = (float(vx), float(vy), float(wz))
        dur = float(duration)
        seq = [(target[0], target[1], target[2], dur)]
        moving_prev = math.hypot(self._last_applied[0], self._last_applied[1]) > 0.05
        moving_now = math.hypot(target[0], target[1]) > 0.05
        if self.smooth and moving_prev and moving_now and dur >= 0.25:
            # blend from the previously applied command to the new one during the first
            # part of the chunk, all inside one velocity_sequence call (the SDK blocks
            # until the sequence ends, so a single smooth multi-segment sequence avoids
            # abrupt stop/go transitions between chunks)
            n_sub = max(2, int(round(dur / self.substep_s)))
            seg_d = dur / n_sub
            ramp = self.ramp_frac
            prev = self._last_applied
            seq = []
            for i in range(n_sub):
                u = (i + 1) / n_sub
                a = min(1.0, u / ramp)
                a = a * a * (3.0 - 2.0 * a)
                sx = prev[0] + (target[0] - prev[0]) * a
                sy = prev[1] + (target[1] - prev[1]) * a
                sx, sy = self._shape_linear(sx, sy)
                sw = prev[2] + (target[2] - prev[2]) * a
                seq.append((float(sx), float(sy), float(sw), float(seg_d)))
        self._client.velocity_sequence(
            seq,
            gait="walk",
            speed_ratio=self.speed_ratio,
            stand_down_after=False,
            show_progress=False,
        )
        self._last_applied = target

    # ------------------------------------------------------------ robot API
    @property
    def sim_time(self) -> float:
        return time.monotonic() - self._t0

    def pose(self) -> Tuple[float, float, float]:
        with self._lock:
            return self._pose

    def pose_z(self) -> float:
        with self._lock:
            return self._pose_z

    def cloud_to_world(self, points_base) -> np.ndarray:
        """Transform base_link-frame 3D points to the map/world frame (N x 3 float32).

        Uses the latest SDK pose: relative position (x, y), relative yaw, raw roll/pitch
        (so slopes are transformed into a gravity-aligned map frame) and the calibrated
        ground-z offset (startup ground point becomes z = 0).
        """
        pts = np.asarray(points_base, dtype=np.float64)
        if pts.ndim != 2 or pts.shape[0] == 0:
            return np.zeros((0, 3), dtype=np.float32)
        with self._lock:
            raw = self._full_raw
            off = self._offset
            zoff = self._z_offset
        if raw is None:
            return np.zeros((0, 3), dtype=np.float32)
        rx, ry, rz, roll, pitch, yaw = raw
        yaw_rel = _wrap(yaw - off[2])
        rot = _rot_matrix(roll, pitch, yaw_rel)
        pw = pts @ rot.T
        pw[:, 0] += rx - off[0]
        pw[:, 1] += ry - off[1]
        pw[:, 2] += rz - zoff
        return pw.astype(np.float32)

    def velocity_world(self) -> Tuple[float, float]:
        with self._lock:
            return self._vel_world

    def camera_pose(self) -> Tuple[float, float, float]:
        x, y, yaw = self.pose()
        return x + 0.33 * math.cos(yaw), y + 0.33 * math.sin(yaw), 0.45

    def set_command(self, vx: float, vy: float, yaw_rate: float = 0.0) -> None:
        vx = max(-self.max_vx, min(self.max_vx, float(vx)))
        vy = max(-self.max_vy, min(self.max_vy, float(vy)))
        yaw_rate = max(-self.max_wz, min(self.max_wz, float(yaw_rate)))
        with self._lock:
            self._cmd = (vx, vy, yaw_rate)
            self._cmd_stamp = time.monotonic()

    def stop(self) -> None:
        with self._lock:
            self._cmd = (0.0, 0.0, 0.0)
            self._cmd_stamp = 0.0

    def close(self) -> None:
        self._stop_evt.set()
        self._thread.join(timeout=3.0)

    def status(self) -> dict:
        with self._lock:
            return {"addr": self.robot_addr, "connected": self._connected,
                    "state": self._state_name, "motion_enabled": self.motion_enabled,
                    "last_error": self.last_error}
