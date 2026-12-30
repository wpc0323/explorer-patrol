"""Dobot Explorer quadruped in MuJoCo driven by the official ONNX velocity policy.

The policy is a 50 Hz velocity-tracking locomotion controller: observation is 48-D
(lin_vel 3, ang_vel 3, projected gravity 3, command 3, joint pos 12, joint vel 12,
last action 12) and the output is 12 joint targets fed through a 200 Hz PD loop.
It tracks forward / lateral body velocity well (holonomic). The released ONNX
checkpoint does not produce yaw rotation for the yaw-rate command, so in this
simulation yaw stays at the initial heading; the real-robot adapter can still
forward yaw-rate commands to the SDK.
"""
from __future__ import annotations

from typing import Optional, Tuple

import mujoco
import numpy as np
import onnxruntime as ort
import yaml

from .arena import DYNAMIC_OBSTACLES, ROBOT_START
from .config import DOBOT_YAML, POLICY_ONNX
from .scene import CAM_SITE, DYNAMIC_PREFIX, STATIC_PREFIX, build_scene_xml

TRAIN_JOINT_ORDER = [
    "joint_front_left_abad", "joint_front_left_thigh_pitch", "joint_front_left_calf_pitch",
    "joint_front_right_abad", "joint_front_right_thigh_pitch", "joint_front_right_calf_pitch",
    "joint_rear_left_abad", "joint_rear_left_thigh_pitch", "joint_rear_left_calf_pitch",
    "joint_rear_right_abad", "joint_rear_right_thigh_pitch", "joint_rear_right_calf_pitch",
]


def yaw_from_quat_wxyz(q) -> float:
    w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    return float(np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))


class QuadrupedSim:
    def __init__(self, scene_xml: Optional[str] = None, realtime: bool = False,
                 dynamic_obstacles=None):
        self.cfg = yaml.safe_load(DOBOT_YAML.read_text(encoding="utf-8"))
        self.dynamic_obstacle_list = list(DYNAMIC_OBSTACLES if dynamic_obstacles is None
                                          else dynamic_obstacles)
        self.scene_xml = scene_xml or str(build_scene_xml())
        self.m = mujoco.MjModel.from_xml_path(self.scene_xml)
        self.d = mujoco.MjData(self.m)

        self.sim_dt = float(self.cfg.get("simulation_dt", 0.005))
        self.decimation = int(self.cfg.get("control_decimation", 4))
        self.m.opt.timestep = self.sim_dt
        self.kp = float(self.cfg.get("kp", 10.0))
        self.kd = float(self.cfg.get("kd", 1.0))
        self.tau_limit = np.array(self.cfg["tau_limit"], dtype=np.float32)
        self.action_scale = float(self.cfg.get("action_scale", 0.25))
        self.lin_scale = float(self.cfg.get("lin_vel_scale", 1.0))
        self.ang_scale = float(self.cfg.get("ang_vel_scale", 0.25))
        self.dof_vel_scale = float(self.cfg.get("dof_vel_scale", 0.05))
        self.clip_obs = float(self.cfg.get("clip_obs", 100.0))
        self.clip_actions = float(self.cfg.get("clip_actions", 100.0))
        self.num_obs = int(self.cfg.get("num_obs", 48))
        self.default_train = np.array(self.cfg["default_angles"], dtype=np.float32)
        self.cmd_xy_deadzone = float(self.cfg.get("cmd_xy_deadzone", 0.2))
        self.init_height = float(self.cfg.get("init_base_height", 0.37))

        mj_names = [self.m.joint(i).name for i in range(self.m.njnt)
                    if self.m.jnt_type[i] != mujoco.mjtJoint.mjJNT_FREE]
        if mj_names != TRAIN_JOINT_ORDER:
            self.t2m = np.array([mj_names.index(j) for j in TRAIN_JOINT_ORDER])
            self.m2t = np.argsort(self.t2m)
        else:
            self.t2m = np.arange(12)
            self.m2t = np.arange(12)
        self.default_mj = self.default_train[self.m2t].copy()

        self.sess = ort.InferenceSession(str(POLICY_ONNX), providers=["CPUExecutionProvider"])
        self._in = self.sess.get_inputs()[0].name
        self._out = self.sess.get_outputs()[0].name

        self.trunk_id = self.m.body("link_trunk").id
        self.cam_site_id = self.m.site(CAM_SITE).id
        self.dyn_geom_ids = {}
        for gid in range(self.m.ngeom):
            name = self.m.geom(gid).name
            if name.startswith(DYNAMIC_PREFIX) and name.endswith("_geom"):
                self.dyn_geom_ids[gid] = name[len(DYNAMIC_PREFIX):-len("_geom")]

        self.action = np.zeros(12, dtype=np.float32)
        self.target_mj = self.default_mj.copy()
        self.cmd = np.zeros(3, dtype=np.float32)
        self.sim_time = 0.0
        self._counter = 0
        self.reset(*ROBOT_START[:2], ROBOT_START[2])

    # ------------------------------------------------------------------ setup
    def reset(self, x: float, y: float, yaw: float) -> None:
        self.d.qpos[0:3] = [x, y, self.init_height]
        self.d.qpos[3:7] = [np.cos(yaw / 2.0), 0.0, 0.0, np.sin(yaw / 2.0)]
        self.d.qpos[7:] = self.default_mj
        self.d.qvel[:] = 0.0
        mujoco.mj_forward(self.m, self.d)
        self.action[:] = 0.0
        self.target_mj = self.default_mj.copy()
        self.cmd[:] = 0.0
        self.sim_time = 0.0
        self._counter = 0

    # ------------------------------------------------------------------ control
    def set_command(self, vx: float, vy: float, yaw_rate: float = 0.0) -> None:
        """Body-frame velocity command in m/s (x forward, y left) and rad/s."""
        c = np.array([vx, vy, yaw_rate], dtype=np.float32)
        if float(np.hypot(c[0], c[1])) < self.cmd_xy_deadzone:
            c[0] = 0.0
            c[1] = 0.0
        self.cmd = c

    def stop(self) -> None:
        self.cmd[:] = 0.0

    def _obs_from(self, data, cmd, action) -> np.ndarray:
        """Build the 48-D policy observation from any MjData (real or shadow rollout)."""
        quat_wxyz = data.sensor("orientation").data
        omega = data.sensor("angular-velocity").data
        lin_vel = data.sensor("linear-velocity").data
        w, qx, qy, qz = [float(v) for v in quat_wxyz]
        # world gravity direction (0, 0, -1) expressed in the body frame
        gravity = np.array([
            2.0 * (w * qy - qx * qz),
            -2.0 * (w * qx + qy * qz),
            -(1.0 - 2.0 * (qx * qx + qy * qy)),
        ], dtype=np.float32)

        qj = data.qpos[7:][self.m2t].astype(np.float32)
        dqj = data.qvel[6:][self.m2t].astype(np.float32)

        obs = np.zeros(self.num_obs, dtype=np.float32)
        obs[0:3] = lin_vel * self.lin_scale
        obs[3:6] = omega * self.ang_scale
        obs[6:9] = gravity
        obs[9:12] = np.asarray(cmd, dtype=np.float32) * np.array(
            [self.lin_scale, self.lin_scale, self.ang_scale], dtype=np.float32)
        obs[12:24] = qj - self.default_train
        obs[24:36] = dqj * self.dof_vel_scale
        obs[36:48] = action
        return np.clip(obs, -self.clip_obs, self.clip_obs)

    def _policy_output(self, obs: np.ndarray) -> np.ndarray:
        out = self.sess.run([self._out], {self._in: obs.reshape(1, self.num_obs)})[0].squeeze()
        return np.clip(out, -self.clip_actions, self.clip_actions).astype(np.float32)

    def _policy_step(self) -> None:
        obs = self._obs_from(self.d, self.cmd, self.action)
        self.action = self._policy_output(obs)
        target_train = self.action * self.action_scale + self.default_train
        self.target_mj = target_train[self.t2m].astype(np.float64)

    def step(self) -> None:
        tau = self.kp * (self.target_mj - self.d.qpos[7:]) - self.kd * self.d.qvel[6:]
        self.d.ctrl[:] = np.clip(tau, -self.tau_limit, self.tau_limit)
        mujoco.mj_step(self.m, self.d)
        self._counter += 1
        self.sim_time += self.sim_dt
        if self._counter % self.decimation == 0:
            self._policy_step()

    def advance(self, seconds: float) -> None:
        n = int(round(seconds / self.sim_dt))
        for _ in range(n):
            self.step()

    def settle(self, seconds: float = 0.5) -> None:
        self.cmd[:] = 0.0
        self.advance(seconds)

    # ------------------------------------------------------------------ state
    def pose(self) -> Tuple[float, float, float]:
        q = self.d.qpos
        return float(q[0]), float(q[1]), yaw_from_quat_wxyz(q[3:7])

    def pose_z(self) -> float:
        """Body height above the floor (m) — map frame z."""
        return float(self.d.qpos[2])

    def velocity_world(self) -> Tuple[float, float]:
        """Measured body velocity rotated into the world frame (m/s)."""
        yaw = self.pose()[2]
        vx, vy = self.d.sensor("linear-velocity").data[:2]
        c, s = np.cos(yaw), np.sin(yaw)
        return float(c * vx - s * vy), float(s * vx + c * vy)

    def camera_pose(self) -> Tuple[float, float, float]:
        """World (x, y, height) of the depth camera site; yaw equals body yaw."""
        p = self.d.site_xpos[self.cam_site_id]
        return float(p[0]), float(p[1]), float(p[2])

    def dynamic_obstacles(self) -> list[dict]:
        out = []
        for ob in self.dynamic_obstacle_list:
            x, y = ob.position_at(self.sim_time)
            vx, vy = ob.velocity_at(self.sim_time)
            out.append({"name": ob.name, "x": x, "y": y, "vx": vx, "vy": vy, "radius": ob.radius})
        return out

    # ------------------------------------------------------------------ contacts
    def _contact_geoms(self) -> list[Tuple[str, str]]:
        pairs = []
        for i in range(self.d.ncon):
            con = self.d.contact[i]
            g1 = self.m.geom(con.geom1).name
            g2 = self.m.geom(con.geom2).name
            pairs.append((g1, g2))
        return pairs

    def touching_static(self) -> bool:
        for g1, g2 in self._contact_geoms():
            if g1.startswith(STATIC_PREFIX) or g2.startswith(STATIC_PREFIX):
                return True
        return False

    def touching_dynamic(self) -> bool:
        for g1, g2 in self._contact_geoms():
            if g1.startswith(DYNAMIC_PREFIX) or g2.startswith(DYNAMIC_PREFIX):
                return True
        return False

    def update_dynamic_obstacles(self) -> None:
        """Move mocap obstacle bodies to their scripted positions at the current sim time."""
        for i, ob in enumerate(self.dynamic_obstacle_list):
            x, y = ob.position_at(self.sim_time)
            body_id = self.m.body(f"{DYNAMIC_PREFIX}{ob.name}").id
            adr = self.m.body_mocapid[body_id]
            if adr >= 0:
                self.d.mocap_pos[adr] = [x, y, ob.height / 2.0]
