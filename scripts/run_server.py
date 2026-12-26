"""Run the simulated quadruped + LAN web server (annotate page and control page).

Examples:
    python scripts/run_server.py                       # headless, real time, 0.0.0.0:8765
    python scripts/run_server.py --port 8765 --viewer  # also open a MuJoCo window
    python scripts/run_server.py --fast --duration 30  # no wall-clock pacing (batch tests)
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
from patrol.mapping import SCAN_PERIOD_S, MappingSession  # noqa: E402
from patrol.navigator import Navigator  # noqa: E402
from patrol.perception import DepthCameraPerception  # noqa: E402
from patrol.robot import QuadrupedSim  # noqa: E402
from patrol.safety import QuadrupedSafetyGuard  # noqa: E402
from patrol.server import PatrolRuntime, PatrolServer  # noqa: E402

PERCEPTION_PERIOD = 0.08  # seconds of sim time between perception frames (12.5 Hz)


def lan_ip() -> str:
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("10.255.255.255", 1))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except OSError:
        return "127.0.0.1"


def main() -> int:
    parser = argparse.ArgumentParser(description="Explorer quadruped sim + LAN waypoint web")
    parser.add_argument("--map", default=str(DEFAULT_MAP_YAML))
    parser.add_argument("--waypoints", default=str(DEFAULT_WAYPOINTS_YAML))
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--fast", action="store_true", help="do not pace simulation to wall clock")
    parser.add_argument("--viewer", action="store_true", help="open a MuJoCo viewer window")
    parser.add_argument("--no-browser", action="store_true")
    parser.add_argument("--duration", type=float, default=0.0, help="max sim seconds (0 = unlimited)")
    parser.add_argument("--no-guard", action="store_true", help="disable the rollout safety guard")
    args = parser.parse_args()

    omap = OccupancyMap.load(args.map)
    session = AnnotationSession(omap, args.waypoints)
    robot = QuadrupedSim()
    perception = DepthCameraPerception()
    guard = None if args.no_guard else QuadrupedSafetyGuard(robot, omap)
    nav = Navigator(omap, guard=guard)
    mapping = MappingSession()
    robot.settle(0.6)
    nav.set_pose_from_robot(robot)

    runtime = PatrolRuntime(omap, session, nav, mapping=mapping)
    server = PatrolServer(runtime, host=args.host, port=args.port)
    server.start()

    ip = lan_ip()
    print(f"[explorer-patrol] map: {args.map}  ({omap.width}x{omap.height} @ {omap.resolution} m)")
    if session.load_warning:
        print(f"[explorer-patrol] 警告: {session.load_warning}")
    print(f"[explorer-patrol] 页面   http://{ip}:{server.port}/          (本机 http://127.0.0.1:{server.port}/)")
    print(f"[explorer-patrol] 单页三模式：导航 / 标定 / 建图（建图模式 WASD 手动遥控 + 360° 虚拟激光实时建图）")
    print(f"[explorer-patrol] 预测式安全防护（影子 rollout）：{'开启' if guard is not None else '关闭'}")
    print("[explorer-patrol] Ctrl+C 结束（或在页面点击退出时调用 /api/shutdown）")
    if not args.no_browser:
        threading.Timer(0.5, lambda: webbrowser.open(f"http://127.0.0.1:{server.port}/")).start()

    viewer = None
    if args.viewer:
        import mujoco.viewer
        viewer = mujoco.viewer.launch_passive(robot.m, robot.d)

    steps_per_tick = robot.decimation
    dt_tick = robot.sim_dt * steps_per_tick
    tracks = []
    last_sense = -1e9
    last_pub = -1e9
    last_map_scan = -1e9
    t_wall_start = time.perf_counter()
    try:
        while runtime.running:
            t_tick = time.perf_counter()
            for _ in range(steps_per_tick):
                robot.update_dynamic_obstacles()
                robot.step()
            if runtime.active_mode == "mapping" and robot.sim_time - last_map_scan >= SCAN_PERIOD_S - 1e-9:
                mapping.scan(robot, robot.m, robot.d)
                last_map_scan = robot.sim_time
            if robot.sim_time - last_sense >= PERCEPTION_PERIOD - 1e-9:
                tracks = perception.sense(robot.m, robot.d, robot, robot.sim_time)
                last_sense = robot.sim_time
            tele = runtime.teleop_command() if runtime.active_mode == "mapping" else None
            if tele is not None:
                if guard is not None:
                    tele = guard.approve(*tele)
                robot.set_command(*tele)
                nav.set_pose_from_robot(robot)
            else:
                nav.update(robot, tracks, dt_tick)
            if robot.sim_time - last_pub >= dt_tick - 1e-9:
                runtime.publish(robot, tracks, perception.fov(robot))
                last_pub = robot.sim_time
            if viewer is not None:
                if viewer.is_running():
                    viewer.sync()
                else:
                    break
            if args.duration and robot.sim_time >= args.duration:
                break
            if not args.fast:
                remaining = dt_tick - (time.perf_counter() - t_tick)
                if remaining > 0:
                    time.sleep(remaining)
    except KeyboardInterrupt:
        pass
    finally:
        robot.stop()
        if viewer is not None:
            try:
                viewer.close()
            except Exception:
                pass
        server.shutdown()
        runtime.publish(robot, tracks, perception.fov(robot))
        print("\n[explorer-patrol] stopped")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
