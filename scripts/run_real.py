"""Run our explorer-patrol web/navigation stack on the REAL quadruped.

Hardware interface = official body SDK only (`dobot_quad`, robot service at
192.168.5.2:50051).  The official navigation service (50052), its maps and ROS2
manager are NOT used: mapping / annotation / A* / navigation / web UI are all
this project's own code.

Run on the robot's Ubuntu with the SDK venv (it has dobot_quad + gRPC + PyYAML;
numpy is installed offline from ~/explorer-vision/wheels)::

    ~/wrc_sdk/venv/bin/python3 scripts/run_real.py --no-browser --read-only
    ~/wrc_sdk/venv/bin/python3 scripts/run_real.py --no-browser --speed 0.35 --speed-ratio 70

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
from patrol.gridmap import OccupancyMap  # noqa: E402
from patrol.mapping import MappingSession  # noqa: E402
from patrol.navigator import Navigator  # noqa: E402
from patrol.real_backend import RealQuadruped  # noqa: E402
from patrol.real_sensors import ScanPerception  # noqa: E402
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
    """Lidar coverage (360 deg, 6 m) drawn from the robot pose."""

    def __init__(self, hfov_deg: float = 360.0, range_m: float = 6.0):
        self.hfov_deg = hfov_deg
        self.range_m = range_m

    def fov(self, robot) -> dict:
        cx, cy, _ = robot.camera_pose()
        return {"x": round(cx, 3), "y": round(cy, 3), "yaw": round(robot.pose()[2], 4),
                "hfov_deg": self.hfov_deg, "range_m": self.range_m, "type": "depth_camera"}


def main() -> int:
    ap = argparse.ArgumentParser(description="explorer-patrol REAL robot mode (body SDK only)")
    ap.add_argument("--robot", default="192.168.5.2:50051", help="官方本体控制 gRPC 地址")
    ap.add_argument("--map", default=None,
                    help="我们自己建图保存的地图 yaml；不传则从空白未知地图启动（先建图，不能标定/前往）")
    ap.add_argument("--waypoints", default=None,
                    help="标定点文件；默认 --map 同名 .yaml 旁的 waypoints.yaml 或 maps/real_waypoints.yaml")
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--speed", type=float, default=0.35,
                    help="下发给机器人的巡航速度指令 m/s（RL 步态需 ≥0.30 才会迈步，实测地面速度约为指令的 0.4~0.5 倍）")
    ap.add_argument("--speed-ratio", type=int, default=70,
                    help="SDK 速度档位 10~100（实测 <50 时小速度指令几乎原地不动，默认 70）")
    ap.add_argument("--turn-cmd", type=float, default=0.4, help="原地转向角速度 rad/s")
    ap.add_argument("--steer-cmd", type=float, default=0.3, help="边走边修正角速度 rad/s")
    ap.add_argument("--allow-goto", action="store_true",
                    help="允许自动前往（确认当前加载的地图与真实场地一致后才加）")
    ap.add_argument("--read-only", action="store_true", help="只读位姿/状态，不发送任何运动指令")
    ap.add_argument("--no-browser", action="store_true")
    args = ap.parse_args()

    if args.map:
        omap = OccupancyMap.load(args.map)
        waypoints_path = args.waypoints or str(Path(args.map).with_name("real_waypoints.yaml"))
        print(f"[real] 加载我们自己的地图: {args.map}")
    else:
        # Never fall back to the simulation demo map on the real robot: start from a
        # blank unknown grid so nothing can be annotated/navigated until a real map
        # has been built by our own mapping session.
        import numpy as np
        from patrol.arena import MAP_ORIGIN, MAP_RESOLUTION, MAP_SIZE

        n = int(round(MAP_SIZE / MAP_RESOLUTION))
        omap = OccupancyMap(occ=np.zeros((n, n), dtype=bool), unknown=np.ones((n, n), dtype=bool),
                            resolution=MAP_RESOLUTION, origin=MAP_ORIGIN)
        waypoints_path = args.waypoints or str(ROOT / "maps" / "real_waypoints.yaml")
        print("[real] 未指定 --map：以空白未知地图启动（不再加载仿真 demo_map）；请先建图，"
              "保存后用 --map maps/<name>.yaml 启动")
    session = AnnotationSession(omap, waypoints_path)
    mapping = MappingSession()

    print(f"[real] 连接本体 SDK: {args.robot} ...", flush=True)
    robot = RealQuadruped(args.robot, speed_ratio=args.speed_ratio, motion_enabled=not args.read_only)
    st = robot.status()
    print(f"[real] 已连接: state={st['state']} addr={st['addr']} motion_enabled={st['motion_enabled']}")

    nav = Navigator(omap, speed=args.speed, guard=None, real_units=True,
                    goto_enabled=args.allow_goto,
                    turn_cmd=args.turn_cmd, steer_cmd=args.steer_cmd)
    nav.set_pose_from_robot(robot)
    map_name = Path(args.map).stem if args.map else None
    runtime = PatrolRuntime(omap, session, nav, mapping=mapping, map_name=map_name)
    server = PatrolServer(runtime, host=args.host, port=args.port)
    server.start()
    fov_source = RealFov()
    perception = ScanPerception(omap)

    ip = lan_ip()
    print(f"[real] 页面   http://{ip}:{server.port}/   (本机 http://127.0.0.1:{server.port}/)")
    print(f"[real] 巡航速度 {args.speed:.2f} m/s · 速度档位 {args.speed_ratio} · 自动前往: {'开启' if args.allow_goto else '关闭'}")
    print("[real] 激光桥接（另开一个 SSH 标签页运行，system python3）：")
    print("       source /opt/ros/humble/setup.bash && source ~/robot_controller_release/ros2_packages/setup.bash")
    print(f"       /usr/bin/python3 <项目>/scripts/real_sensor_bridge.py --url http://127.0.0.1:{server.port}/api/sensor/scan")
    if args.read_only:
        print("[real] 只读模式：只显示位姿/状态，不会让机器人运动（去掉 --read-only 才发送速度指令）")
    else:
        print("[real] 安全提醒：确认机器狗已站稳（WALK）、周围 2 m 内空旷、手握遥控器可随时 LT+B 趴下；")
        print("[real] 建图模式里的 WASD/方向按钮会用低速驱动真机（不是仿真）；先小步试、随时点「立即停止」")
    if not args.no_browser:
        threading.Timer(0.5, lambda: webbrowser.open(f"http://127.0.0.1:{server.port}/")).start()

    tracks: list = []
    last_scan_seq = 0
    last_cloud_seq = 0
    last_map_version = runtime.map_version
    dt = 0.05
    last_pub = -1e9
    try:
        while runtime.running:
            t_tick = time.perf_counter()
            if runtime.map_version != last_map_version:
                # map was hot-swapped after saving in mapping mode: red-dot perception
                # must use the new occupancy grid (and old tracks are meaningless)
                last_map_version = runtime.map_version
                perception = ScanPerception(runtime.omap)
                tracks = []
            tele = runtime.teleop_command() if runtime.active_mode == "mapping" else None
            if tele is not None:
                robot.set_command(*tele)
                nav.set_pose_from_robot(robot)
            else:
                nav.update(robot, tracks, dt)
            scan = runtime.latest_scan(max_age_s=0.8)
            if scan is not None:
                if scan["seq"] != last_scan_seq:
                    last_scan_seq = scan["seq"]
                    pose = robot.pose()
                    if runtime.active_mode == "mapping":
                        try:
                            mapping.integrate_scan(pose[0], pose[1], pose[2], scan["ranges"],
                                                   scan["angle_min"], scan["angle_increment"],
                                                   min(scan["range_max"], 6.0))
                        except Exception as exc:
                            print("[real] mapping scan error:", exc, flush=True)
                    try:
                        tracks = perception.update(pose, scan["ranges"], scan["angle_min"],
                                                   scan["angle_increment"], robot.sim_time, scan["range_max"])
                    except Exception as exc:
                        print("[real] perception error:", exc, flush=True)
                        tracks = []
            else:
                tracks = []
            # 3D point cloud from the bridge (base_link frame) -> world frame -> Map3D
            cloud = runtime.latest_cloud(max_age_s=0.8)
            if cloud is not None and cloud["seq"] != last_cloud_seq:
                last_cloud_seq = cloud["seq"]
                if runtime.active_mode == "mapping":
                    try:
                        pts_w = robot.cloud_to_world(cloud["points"])
                        if pts_w.shape[0]:
                            mapping.map3d.integrate(pts_w)
                    except Exception as exc:
                        print("[real] cloud integrate error:", exc, flush=True)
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
