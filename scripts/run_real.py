"""Run our explorer-patrol web/navigation stack on the REAL quadruped.

Hardware interface = official body SDK only (`dobot_quad`, robot service at
192.168.5.2:50051).  The official navigation service (50052), its maps and ROS2
manager are NOT used: mapping / annotation / A* / navigation / web UI are all
this project's own code.

Run on the robot's Ubuntu with the SDK venv (it has dobot_quad + gRPC + PyYAML;
numpy is installed offline from ~/explorer-vision/wheels)::

    ~/wrc_sdk/venv/bin/python3 scripts/run_real.py --no-browser --read-only
    ~/wrc_sdk/venv/bin/python3 scripts/run_real.py --no-browser --speed 0.12 --speed-ratio 30

Safety defaults:
* `--read-only` never sends motion commands (only reads pose/state);
* automatic "goto" navigation is disabled unless `--allow-goto` is passed, because
  the loaded map must match the real room first;
* speeds are clamped in RealQuadruped and every motion command expires after 0.6 s;
* robot must already be standing (WALK state) before running; keep the remote
  controller ready (LT+B = lie down / emergency).
"""
from __future__ import annotations

import argparse
import socket
import sys
import threading
import time
import webbrowser
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from patrol.annotation import AnnotationSession  # noqa: E402
from patrol.config import DEFAULT_MAP_YAML, DEFAULT_WAYPOINTS_YAML  # noqa: E402
from patrol.gridmap import OccupancyMap  # noqa: E402
from patrol.mapping import MappingSession  # noqa: E402
from patrol.navigator import Navigator  # noqa: E402
from patrol.real_backend import RealQuadruped  # noqa: E402
from patrol.server import PatrolRuntime, PatrolServer  # noqa: E402


def lan_ip() -> str:
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("10.255.255.255", 1))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except OSError:
        return "127.0.0.1"


class RealFov:
    """Front depth-camera FOV wedge from the robot pose (no real obstacle stream yet)."""

    def __init__(self, hfov_deg: float = 86.0, range_m: float = 4.0):
        self.hfov_deg = hfov_deg
        self.range_m = range_m

    def fov(self, robot) -> dict:
        cx, cy, _ = robot.camera_pose()
        return {"x": round(cx, 3), "y": round(cy, 3), "yaw": round(robot.pose()[2], 4),
                "hfov_deg": self.hfov_deg, "range_m": self.range_m, "type": "depth_camera"}


def main() -> int:
    ap = argparse.ArgumentParser(description="explorer-patrol REAL robot mode (body SDK only)")
    ap.add_argument("--robot", default="192.168.5.2:50051", help="官方本体控制 gRPC 地址")
    ap.add_argument("--map", default=str(DEFAULT_MAP_YAML))
    ap.add_argument("--waypoints", default=str(DEFAULT_WAYPOINTS_YAML))
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--speed", type=float, default=0.12, help="巡航速度 m/s（真机建议 0.10~0.20）")
    ap.add_argument("--speed-ratio", type=int, default=30, help="SDK 速度档位 10~100")
    ap.add_argument("--turn-cmd", type=float, default=0.4, help="原地转向角速度 rad/s")
    ap.add_argument("--steer-cmd", type=float, default=0.3, help="边走边修正角速度 rad/s")
    ap.add_argument("--allow-goto", action="store_true",
                    help="允许自动前往（确认当前加载的地图与真实场地一致后才加）")
    ap.add_argument("--read-only", action="store_true", help="只读位姿/状态，不发送任何运动指令")
    ap.add_argument("--no-browser", action="store_true")
    args = ap.parse_args()

    omap = OccupancyMap.load(args.map)
    session = AnnotationSession(omap, args.waypoints)
    mapping = MappingSession()

    print(f"[real] 连接本体 SDK: {args.robot} ...", flush=True)
    robot = RealQuadruped(args.robot, speed_ratio=args.speed_ratio, motion_enabled=not args.read_only)
    st = robot.status()
    print(f"[real] 已连接: state={st['state']} addr={st['addr']} motion_enabled={st['motion_enabled']}")

    nav = Navigator(omap, speed=args.speed, guard=None, real_units=True,
                    goto_enabled=args.allow_goto,
                    turn_cmd=args.turn_cmd, steer_cmd=args.steer_cmd)
    nav.set_pose_from_robot(robot)
    runtime = PatrolRuntime(omap, session, nav, mapping=mapping)
    server = PatrolServer(runtime, host=args.host, port=args.port)
    server.start()
    fov_source = RealFov()

    ip = lan_ip()
    print(f"[real] 页面   http://{ip}:{server.port}/   (本机 http://127.0.0.1:{server.port}/)")
    print(f"[real] 巡航速度 {args.speed:.2f} m/s · 速度档位 {args.speed_ratio} · 自动前往: {'开启' if args.allow_goto else '关闭'}")
    if args.read_only:
        print("[real] 只读模式：只显示位姿/状态，不会让机器人运动（去掉 --read-only 才发送速度指令）")
    else:
        print("[real] 安全提醒：确认机器狗已站稳（WALK）、周围 2 m 内空旷、手握遥控器可随时 LT+B 趴下；")
        print("[real] 建图模式里的 WASD/方向按钮会用低速驱动真机（不是仿真）；先小步试、随时点「立即停止」")
    if not args.no_browser:
        threading.Timer(0.5, lambda: webbrowser.open(f"http://127.0.0.1:{server.port}/")).start()

    tracks: list = []
    dt = 0.05
    last_pub = -1e9
    try:
        while runtime.running:
            t_tick = time.perf_counter()
            tele = runtime.teleop_command() if runtime.active_mode == "mapping" else None
            if tele is not None:
                robot.set_command(*tele)
                nav.set_pose_from_robot(robot)
            else:
                nav.update(robot, tracks, dt)
            if time.perf_counter() - last_pub >= dt - 1e-3:
                runtime.publish(robot, tracks, fov_source.fov(robot))
                last_pub = time.perf_counter()
            remaining = dt - (time.perf_counter() - t_tick)
            if remaining > 0:
                time.sleep(remaining)
    except KeyboardInterrupt:
        pass
    finally:
        robot.stop()
        time.sleep(0.6)
        robot.close()
        server.shutdown()
        print("\n[real] stopped")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
