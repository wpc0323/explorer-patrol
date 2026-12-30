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
from patrol.arena import MAP_ORIGIN, MAP_RESOLUTION, MAP_SIZE, scene_layout  # noqa: E402
from patrol.config import DEFAULT_MAP_YAML, DEFAULT_WAYPOINTS_YAML, MAPS_DIR  # noqa: E402
from patrol.gridmap import OccupancyMap  # noqa: E402
from patrol.map3d import Map3D, bake_scene_points  # noqa: E402
from patrol.mapping import SCAN3D_PERIOD_S, SCAN_PERIOD_S, MappingSession  # noqa: E402
from patrol.scene import build_scene_xml  # noqa: E402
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
    parser.add_argument("--scene", choices=("flat", "terrain"), default="flat",
                        help="flat=默认平地场地；terrain=坡道/台阶/拱门 3D 地形场景")
    parser.add_argument("--map", default=None,
                        help="地图 yaml；不传时 flat 用 demo_map，terrain 用 demo_terrain（不存在则空白未知图）")
    parser.add_argument("--waypoints", default=None,
                        help="标定点文件；不传时 flat 用 maps/waypoints.yaml，terrain 用 maps/terrain_waypoints.yaml")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--fast", action="store_true", help="do not pace simulation to wall clock")
    parser.add_argument("--viewer", action="store_true", help="open a MuJoCo viewer window")
    parser.add_argument("--no-browser", action="store_true")
    parser.add_argument("--duration", type=float, default=0.0, help="max sim seconds (0 = unlimited)")
    parser.add_argument("--no-guard", action="store_true", help="disable the rollout safety guard")
    args = parser.parse_args()

    scene = args.scene
    boxes, dyn_obs = scene_layout(scene)
    scene_xml = str(build_scene_xml(boxes=boxes, dynamic=dyn_obs)) if scene == "terrain" else None

    if args.map is None:
        if scene == "terrain":
            p = MAPS_DIR / "demo_terrain.yaml"
            args.map = str(p) if p.is_file() else None
        else:
            args.map = str(DEFAULT_MAP_YAML)
    if args.waypoints is None:
        args.waypoints = (str(DEFAULT_WAYPOINTS_YAML) if scene == "flat"
                          else str(MAPS_DIR / "terrain_waypoints.yaml"))
    if args.map:
        omap = OccupancyMap.load(args.map)
    else:
        import numpy as np
        n = int(round(MAP_SIZE / MAP_RESOLUTION))
        omap = OccupancyMap(occ=np.zeros((n, n), dtype=bool), unknown=np.ones((n, n), dtype=bool),
                            resolution=MAP_RESOLUTION, origin=MAP_ORIGIN)
    session = AnnotationSession(omap, args.waypoints)
    robot = QuadrupedSim(scene_xml=scene_xml, dynamic_obstacles=dyn_obs)
    perception = DepthCameraPerception()
    if args.no_guard or (scene == "terrain" and not ((~omap.occ) & (~omap.unknown)).any()):
        guard = None
    else:
        guard = QuadrupedSafetyGuard(robot, omap)
    nav = Navigator(omap, guard=guard)
    mapping = MappingSession()
    robot.settle(0.6)
    nav.set_pose_from_robot(robot)

    # 3D point cloud / height map of the active scene: reuse <map>.3d.npz if saved,
    # otherwise bake one from a few virtual sensor poses so the web 3D view has data
    t_bake0 = time.perf_counter()
    map3d = None
    p3 = Path(args.map).with_suffix(".3d.npz") if args.map else None
    if p3 is not None and p3.is_file():
        try:
            map3d = Map3D.load(p3)
        except Exception as exc:
            print(f"[explorer-patrol] 3D map load failed ({exc}); re-baking")
    if map3d is None and scene != "terrain":
        try:
            map3d = Map3D(origin=omap.origin, size_m=omap.width * omap.resolution,
                          resolution=omap.resolution)
            pts = bake_scene_points(robot.m, robot.d)
            map3d.integrate(pts)
            print(f"[explorer-patrol] 3D 点云已烘焙: {map3d.stats()['points']} 点 / "
                  f"{map3d.stats()['known_percent']}% 高度格 ({time.perf_counter() - t_bake0:.2f} s)")
        except Exception as exc:
            print(f"[explorer-patrol] 3D 点云烘焙失败: {exc}")
            map3d = Map3D(origin=omap.origin, size_m=omap.width * omap.resolution,
                          resolution=omap.resolution)
    if map3d is None:
        map3d = Map3D(origin=omap.origin, size_m=omap.width * omap.resolution,
                      resolution=omap.resolution)
    if scene == "terrain":
        # 2.5D terrain-aware planning: slope / step-height / free-ceiling constraints
        nav.map3d = map3d
    if scene == "terrain":
        print(f"[explorer-patrol] 场景: terrain（坡道/台阶/拱门），2.5D 地形感知规划已启用"
              f"（坡度≤{nav.max_slope_deg:.0f}°、台阶≤{nav.max_step_m:.2f} m、净高≥{nav.min_ceiling_m:.2f} m）")

    runtime = PatrolRuntime(omap, session, nav, mapping=mapping, map3d=map3d)
    server = PatrolServer(runtime, host=args.host, port=args.port)
    server.start()

    ip = lan_ip()
    print(f"[explorer-patrol] map: {args.map or '(空白未知地图)'}  ({omap.width}x{omap.height} @ {omap.resolution} m)  scene={scene}")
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
    last_map3d = -1e9
    t_wall_start = time.perf_counter()
    try:
        while runtime.running:
            t_tick = time.perf_counter()
            for _ in range(steps_per_tick):
                robot.update_dynamic_obstacles()
                robot.step()
            if runtime.active_mode == "mapping" and scene == "terrain":
                # 3D terrain mapping: build the point cloud, then derive the 2D free/occupied
                # grid from the terrain classification (ramp/stairs/arch passable, walls blocked)
                if robot.sim_time - last_map3d >= SCAN3D_PERIOD_S - 1e-9:
                    try:
                        mapping.scan3d(robot, robot.m, robot.d, ground_fill=True,
                                       gf_az=36, gf_step=0.30, gf_range=5.0)
                        mapping.sync_terrain_occupancy(nav.max_slope_deg, nav.max_step_m,
                                                       nav.min_ceiling_m)
                    except Exception as exc:
                        print(f"[explorer-patrol] scan3d/terrain error: {exc}")
                    last_map3d = robot.sim_time
            elif runtime.active_mode == "mapping":
                if robot.sim_time - last_map_scan >= SCAN_PERIOD_S - 1e-9:
                    mapping.scan(robot, robot.m, robot.d)
                    last_map_scan = robot.sim_time
                if robot.sim_time - last_map3d >= SCAN3D_PERIOD_S - 1e-9:
                    try:
                        mapping.scan3d(robot, robot.m, robot.d)
                    except Exception as exc:
                        print(f"[explorer-patrol] scan3d error: {exc}")
                    last_map3d = robot.sim_time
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
