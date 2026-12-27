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
  velocity command as blocking ``velocity_sequence`` chunks (~0.25 s each);
* if no fresh command arrives for ``cmd_timeout_s`` the thread sends a zero
  velocity chunk so the robot stands still;
* commands are clamped to safe speeds (vx ±0.35 m/s, vy ±0.30 m/s, wz ±0.6 rad/s).
"""
from __future__ import annotations

import math
import threading
import time
from typing import Tuple


def _wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class RealQuadruped:
    def __init__(self, robot_addr: str = "192.168.5.2:50051", speed_ratio: int = 30,
                 chunk_s: float = 0.25, cmd_timeout_s: float = 0.6,
                 motion_enabled: bool = True, pose_offset: bool = True,
                 max_vx: float = 0.35, max_vy: float = 0.30, max_wz: float = 0.6,
                 enable_safety_ready: bool = True):
        from dobot_quad import RobotClient  # only the SDK venv on the robot provides this

        self.robot_addr = robot_addr
        self.speed_ratio = int(speed_ratio)
        self.chunk_s = float(chunk_s)
        self.cmd_timeout_s = float(cmd_timeout_s)
        self.motion_enabled = bool(motion_enabled)
        self.max_vx = float(max_vx)
        self.max_vy = float(max_vy)
        self.max_wz = float(max_wz)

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
        self._cmd = (0.0, 0.0, 0.0)
        self._cmd_stamp = 0.0
        self._pose = (0.0, 0.0, 0.0)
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
        with self._lock:
            if init:
                self._offset = (raw_x, raw_y, raw_yaw) if self._pose_offset else (0.0, 0.0, 0.0)
            ox, oy, oyaw = self._offset
            x, y, yaw = raw_x - ox, raw_y - oy, _wrap(raw_yaw - oyaw)
            c, sn = math.cos(yaw), math.sin(yaw)
            vx, vy = vel[0], vel[1]
            self._pose = (x, y, yaw)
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

    def _send_chunk(self, vx: float, vy: float, wz: float, duration: float) -> None:
        self._client.velocity_sequence(
            [(float(vx), float(vy), float(wz), float(duration))],
            gait="walk",
            speed_ratio=self.speed_ratio,
            stand_down_after=False,
            show_progress=False,
        )

    # ------------------------------------------------------------ robot API
    @property
    def sim_time(self) -> float:
        return time.monotonic() - self._t0

    def pose(self) -> Tuple[float, float, float]:
        with self._lock:
            return self._pose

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
