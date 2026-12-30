import math
import sys
import time
import types
from types import SimpleNamespace

import pytest


class FakeState:
    def __init__(self, pos, ori, vel, state="WALK"):
        self.success = True
        self.current_state = state
        self.robot_state = SimpleNamespace(pos_body=list(pos), ori_body=list(ori), vel_body=list(vel))


class FakeClient:
    instances = []
    raw_pose = [1.0, 2.0, 0.5]
    raw_vel = [0.2, 0.0, 0.0]
    raw_z = 0.31
    raw_ori = None
    state_override = None

    def __init__(self, addr):
        self.addr = addr
        self.calls = []
        self.closed = False
        self.safety = False
        self.walked = 0
        FakeClient.instances.append(self)

    def enable_safety_ready(self):
        self.safety = True

    def walk(self, show_progress=True):
        self.walked += 1
        type(self).state_override = "WALK"

    def get_state(self):
        x, y, yaw = type(self).raw_pose
        ori = list(type(self).raw_ori) if type(self).raw_ori is not None else [0.0, 0.0, yaw]
        return FakeState([x, y, type(self).raw_z], ori, list(type(self).raw_vel),
                         state=type(self).state_override or "WALK")

    def velocity_sequence(self, seq, gait="walk", speed_ratio=None, stand_down_after=True, show_progress=True):
        self.calls.append({"seq": [tuple(v) for v in seq], "gait": gait, "speed_ratio": speed_ratio,
                           "stand_down_after": stand_down_after, "show_progress": show_progress})
        time.sleep(0.005)

    def close(self):
        self.closed = True


@pytest.fixture()
def fake_sdk(monkeypatch):
    FakeClient.instances = []
    FakeClient.raw_pose = [1.0, 2.0, 0.5]
    FakeClient.raw_vel = [0.2, 0.0, 0.0]
    FakeClient.raw_z = 0.31
    FakeClient.raw_ori = None
    FakeClient.state_override = None
    mod = types.ModuleType("dobot_quad")
    mod.RobotClient = FakeClient
    monkeypatch.setitem(sys.modules, "dobot_quad", mod)
    return FakeClient


def test_real_backend_pose_offset_velocity_and_command(fake_sdk):
    from patrol.real_backend import RealQuadruped

    r = RealQuadruped("robot:50051", speed_ratio=30, chunk_s=0.05, cmd_timeout_s=0.2)
    try:
        assert r.status()["connected"] is True and r.status()["state"] == "WALK"
        # initial SDK pose is subtracted -> our map origin
        assert r.pose() == pytest.approx((0.0, 0.0, 0.0), abs=1e-6)
        client = fake_sdk.instances[0]
        assert client.safety is True

        fake_sdk.raw_pose = [1.5, 2.0, 0.5]
        time.sleep(0.2)
        assert r.pose()[:2] == pytest.approx((0.5, 0.0), abs=1e-3)
        vx, vy = r.velocity_world()
        assert vx == pytest.approx(0.2, abs=0.05) and abs(vy) < 0.05

        r.set_command(5.0, -5.0, 9.0)  # clamped to safe limits
        time.sleep(0.3)
        moving = [c for c in client.calls if abs(c["seq"][0][0]) > 1e-6]
        assert moving, "expected a velocity_sequence call"
        last = moving[-1]
        assert last["seq"][0][:3] == pytest.approx((0.35, -0.30, 0.6), abs=1e-6)
        assert last["seq"][0][3] == pytest.approx(0.05)
        assert last["gait"] == "walk" and last["speed_ratio"] == 30
        assert last["stand_down_after"] is False and last["show_progress"] is False

        r.stop()
        time.sleep(0.35)
        zeros = [c for c in client.calls if abs(c["seq"][0][0]) < 1e-9]
        assert zeros and zeros[-1]["stand_down_after"] is False
    finally:
        r.close()
    assert fake_sdk.instances[0].closed is True


def test_real_backend_read_only_never_sends_motion(fake_sdk):
    from patrol.real_backend import RealQuadruped

    r = RealQuadruped("robot:50051", motion_enabled=False)
    try:
        r.set_command(0.2, 0.0, 0.0)
        time.sleep(0.25)
        assert fake_sdk.instances[0].calls == []
        assert r.status()["motion_enabled"] is False
        assert r.pose() == pytest.approx((0.0, 0.0, 0.0), abs=1e-6)
    finally:
        r.close()


def test_slow_command_lifted_and_ready_state_gets_walk_first(fake_sdk):
    from patrol.real_backend import RealQuadruped

    fake_sdk.state_override = "READY"
    r = RealQuadruped("robot:50051", speed_ratio=70, chunk_s=0.05, cmd_timeout_s=0.2)
    try:
        client = fake_sdk.instances[0]
        assert r.status()["state"] == "READY"
        r.set_command(0.1, 0.0, 0.0)   # below the RL gait stepping threshold
        time.sleep(0.35)
        assert client.walked >= 1, "must switch READY -> WALK before sending motion"
        moving = [c for c in client.calls if abs(c["seq"][0][0]) > 1e-6]
        assert moving, "expected a motion chunk"
        last = moving[-1]
        assert last["seq"][0][0] == pytest.approx(0.30, abs=1e-6)   # lifted to min_linear
        assert last["speed_ratio"] == 70
    finally:
        r.close()


def test_real_backend_smooth_multi_segment_chunks(fake_sdk):
    from patrol.real_backend import RealQuadruped

    r = RealQuadruped("robot:50051", speed_ratio=70, chunk_s=0.4, cmd_timeout_s=0.5)
    try:
        r.set_command(0.35, 0.0, 0.0)
        time.sleep(0.12)       # first chunk (from standstill) -> single target segment
        r.set_command(0.35, 0.0, 0.5)
        time.sleep(0.3)
        calls = fake_sdk.instances[0].calls
        multi = [c for c in calls if len(c["seq"]) > 1]
        assert multi, "expected a smoothed multi-segment velocity_sequence"
        seq = multi[-1]["seq"]
        assert len(seq) >= 3
        total = sum(s[3] for s in seq)
        assert total == pytest.approx(0.4, abs=0.02)
        assert all(s[3] > 0.02 for s in seq)
        # target reached at the end of the sequence, and linear speed never drops into no-step zone
        assert seq[-1][0] == pytest.approx(0.35, abs=1e-6)
        assert seq[-1][2] == pytest.approx(0.5, abs=1e-6)
        assert all(abs(s[0]) >= 0.30 - 1e-6 for s in seq)
    finally:
        r.close()


def test_real_cloud_to_world_flat_and_pitched_attitude(fake_sdk):
    from patrol.real_backend import RealQuadruped

    r = RealQuadruped("robot:50051", speed_ratio=70, chunk_s=0.4, motion_enabled=False)
    try:
        # flat: ground point in base_link is z=-0.40 -> world ground z = 0 at startup
        p = r.cloud_to_world([[0.0, 0.0, -0.40], [1.0, 0.0, -0.40]])
        assert p.shape == (2, 3)
        assert p[0, 0] == pytest.approx(0.0, abs=1e-4)
        assert p[0, 1] == pytest.approx(0.0, abs=1e-4)
        assert p[0, 2] == pytest.approx(0.0, abs=1e-4)
        assert p[1, 0] == pytest.approx(1.0, abs=1e-4)
        assert p[1, 2] == pytest.approx(0.0, abs=1e-4)

        # move 0.5 m in x without changing yaw: world x shifts, z stays 0
        fake_sdk.raw_pose = [1.5, 2.0, 0.5]
        time.sleep(0.2)
        p = r.cloud_to_world([[0.0, 0.0, -0.40]])
        assert p[0, 0] == pytest.approx(0.5, abs=0.02)
        assert p[0, 1] == pytest.approx(0.0, abs=0.02)
        assert p[0, 2] == pytest.approx(0.0, abs=0.02)

        # pitched body (+0.2 rad) on a ramp: ground point transforms with roll/pitch and z rises
        fake_sdk.raw_z = 0.60
        fake_sdk.raw_ori = [0.0, 0.2, 0.5]
        time.sleep(0.2)
        p = r.cloud_to_world([[0.0, 0.0, -0.40]])
        # expected z = raw_z + (-0.40 * cos(0.2)) - z_offset(=0.31 - 0.40)
        exp_z = 0.60 - 0.40 * math.cos(0.2) + 0.09
        exp_x = 0.5 - 0.40 * math.sin(0.2)
        assert p[0, 2] == pytest.approx(exp_z, abs=0.03)
        assert p[0, 0] == pytest.approx(exp_x, abs=0.03)
        assert p[0, 1] == pytest.approx(0.0, abs=0.03)
        # pose_z reflects altitude above the startup ground
        assert r.pose_z() == pytest.approx(0.69, abs=0.02)
    finally:
        r.close()
