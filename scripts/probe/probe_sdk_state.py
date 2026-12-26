"""Read-only probe of the Explorer high-level SDK (gRPC). Run on the Ubuntu host.

Usage:
    cd dobot_quad_sdk/high_level/python && pip install -e .
    python probe_sdk_state.py --robot 192.168.5.2:50051
or over the robot's WiFi AP:
    python probe_sdk_state.py --robot 192.168.1.6:50051

It connects, enables the safety handler, prints robot type / FSM state / telemetry
(pos_body, ori_body, velocities ...) a few times, and exits without sending any
motion command.
"""
from __future__ import annotations

import argparse
import time


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--robot", default="192.168.5.2:50051", help="robot gRPC address")
    ap.add_argument("--samples", type=int, default=5)
    ap.add_argument("--interval", type=float, default=0.2)
    args = ap.parse_args()

    try:
        from dobot_quad import RobotClient
    except ImportError as exc:
        print("无法 import dobot_quad：请在 Ubuntu 主机上先安装高层 SDK。", exc)
        return 2

    print(f"连接 {args.robot} ...")
    with RobotClient(args.robot) as robot:
        for name in ("enable_safety_ready",):
            fn = getattr(robot, name, None)
            if callable(fn):
                fn()
        print("robot_type        :", robot.get_robot_type())
        print("is_quad           :", robot.is_quad())
        print("current_state     :", robot.get_current_state_name())
        print("speed_ratio       :", robot.get_speed_ratio())
        print("obstacle_avoidance:", robot.get_obstacle_avoidance())
        for i in range(args.samples):
            st = robot.get_state()
            rs = getattr(st, "robot_state", None)
            print(f"--- sample {i} success={getattr(st, 'success', '?')} state={getattr(st, 'current_state', '?')}")
            if rs is not None:
                for field in ("pos_body", "ori_body", "vel_body", "omega_body"):
                    val = getattr(rs, field, None)
                    if val is not None:
                        try:
                            print(f"    {field:10s} = [{', '.join(f'{float(v):+.4f}' for v in val)}]")
                        except TypeError:
                            print(f"    {field:10s} = {val}")
            else:
                print("    robot_state field missing; raw:", st)
            time.sleep(args.interval)
    print("\n只读探测完成。下一步可人工做「位姿漂移」测试：")
    print("  1) 空旷场地清出半径 2 m，站起后执行原地转 90°、直行 1 m，再反向回到起点；")
    print("  2) 期间每 0.5 s 记录 pos_body / ori_body，比较回原点后的 (x,y,yaw) 误差；")
    print("  3) 把结果填到 PROBE_RESULTS.md。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
