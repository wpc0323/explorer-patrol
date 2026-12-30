"""Predictive rollout safety guard (idea ported from the reference repo).

The reference repo's ``RolloutSafetyGuard`` copied the live MuJoCo state into a
scratch ``MjData`` and stepped a short candidate rollout before accepting a
locomotion command. Here the same idea is adapted to the quadruped: the shadow
rollout runs both the PD loop and the ONNX policy for a few control ticks, then
rejects a candidate command if during the rollout the robot:

* touches a static arena geom or a dynamic obstacle geom,
* leaves the safe inflated free space of the map (clearance < ``min_clearance``),
* drops below ``min_height`` (falling / crouching), or
* leaves the map bounds.

When the desired command is unsafe the guard tries scaled-down translations,
then rotate-in-place, then a full stop, and counts the intervention.
"""
from __future__ import annotations

import math
from typing import List, Tuple

import mujoco
import numpy as np

from .config import ROBOT_RADIUS
from .gridmap import OccupancyMap
from .scene import DYNAMIC_PREFIX, STATIC_PREFIX


class QuadrupedSafetyGuard:
    def __init__(self, robot, omap: OccupancyMap, horizon_steps: int = 10,
                 min_clearance: float = 0.13, min_height: float = 0.20):
        self.robot = robot
        self.omap = omap
        self.model = robot.m
        self.actual = robot.d
        self.horizon = int(horizon_steps)
        self.min_clearance = float(min_clearance)
        self.min_height = float(min_height)
        self.scratch = mujoco.MjData(self.model)
        self.events = 0
        self._intervening = False
        # ramp / stair geoms are support surfaces (feet touch them while climbing),
        # not obstacles to stop against
        support_prefixes = ("arena_ramp", "arena_stair")
        self._blocked_geoms = {gid for gid in range(self.model.ngeom)
                               if self.model.geom(gid).name.startswith((STATIC_PREFIX, DYNAMIC_PREFIX))
                               and not self.model.geom(gid).name.startswith(support_prefixes)}

    # ------------------------------------------------------------ helpers
    def _normalize(self, vx: float, vy: float, wz: float) -> Tuple[float, float, float]:
        vx, vy, wz = float(vx), float(vy), float(wz)
        if math.hypot(vx, vy) < self.robot.cmd_xy_deadzone:
            vx = vy = 0.0
        return vx, vy, wz

    def _unsafe(self, d: mujoco.MjData) -> bool:
        for i in range(d.ncon):
            contact = d.contact[i]
            if contact.geom1 in self._blocked_geoms or contact.geom2 in self._blocked_geoms:
                return True
        if float(d.qpos[2]) < self.min_height:
            return True
        if self.omap.clearance_at(float(d.qpos[0]), float(d.qpos[1])) < self.min_clearance:
            return True
        return False

    def _rollout(self, vx: float, vy: float, wz: float) -> bool:
        robot = self.robot
        m, d = self.model, self.scratch
        mujoco.mj_copyData(d, m, self.actual)
        cmd = self._normalize(vx, vy, wz)

        # If the caller stopped mid control block, finish that block first to stay
        # aligned with robot._counter % decimation.
        decim = robot.decimation
        pending = (decim - robot._counter % decim) % decim
        action = robot.action.copy()
        target = robot.target_mj.copy()
        blocks = [pending] if pending else []
        blocks += [decim] * self.horizon

        for n_sub in blocks:
            for _ in range(n_sub):
                tau = robot.kp * (target - d.qpos[7:]) - robot.kd * d.qvel[6:]
                d.ctrl[:] = np.clip(tau, -robot.tau_limit, robot.tau_limit)
                mujoco.mj_step(m, d)
                if self._unsafe(d):
                    return False
            obs = robot._obs_from(d, cmd, action)
            action = robot._policy_output(obs)
            target = (action * robot.action_scale + robot.default_train)[robot.t2m].astype(np.float64)
        return True

    def candidates(self, vx: float, vy: float, wz: float) -> List[Tuple[float, float, float]]:
        base = self._normalize(vx, vy, wz)
        raw = [base,
               (base[0] * 0.65, base[1] * 0.65, base[2]),
               (base[0] * 0.40, base[1] * 0.40, base[2]),
               (base[0] * 0.20, base[1] * 0.20, base[2]),
               (0.0, 0.0, base[2]),
               (0.0, 0.0, 0.0)]
        out: List[Tuple[float, float, float]] = []
        for cand in raw:
            cand = self._normalize(*cand)
            if not any(abs(cand[0] - o[0]) < 1e-6 and abs(cand[1] - o[1]) < 1e-6 and abs(cand[2] - o[2]) < 1e-6
                       for o in out):
                out.append(cand)
        return out

    def approve(self, vx: float, vy: float, wz: float) -> Tuple[float, float, float]:
        """Return the first safe command from the fallback ladder.

        ``events`` counts intervention *episodes*: a run of consecutive control
        ticks where the desired command had to be scaled/stopped counts once.
        """
        cands = self.candidates(vx, vy, wz)
        for i, cand in enumerate(cands):
            if self._rollout(*cand):
                if i > 0:
                    if not self._intervening:
                        self.events += 1
                    self._intervening = True
                else:
                    self._intervening = False
                return cand
        if not self._intervening:
            self.events += 1
        self._intervening = True
        return (0.0, 0.0, 0.0)
