"""Probe the depth camera streams (DDS low-level, wired Ethernet only).

Run on the Ubuntu host with the robot connected over Ethernet (192.168.5.x):
    cd dobot_quad_sdk/dist && pip install dds_middleware_python-*.whl
    cd dobot_quad_sdk && export CYCLONEDDS_URI=file://$(pwd)/cyclonedds.xml   # edit enp2s0
    python probe_depth_stream.py --frames 3 --out depth_probe

Subscribes to rt/camera/camera2/image_depth (front) or camera3 (rear), saves
PNG visualisations and prints resolution / encoding / range statistics.
"""
from __future__ import annotations

import argparse
import os
import time

import numpy as np


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--camera", choices=["camera2", "camera3"], default="camera2")
    ap.add_argument("--frames", type=int, default=3)
    ap.add_argument("--out", default="depth_probe")
    ap.add_argument("--timeout", type=float, default=15.0)
    args = ap.parse_args()

    try:
        import dds_middleware_python as dds
        import cv2
    except ImportError as exc:
        print("缺少 DDS Python 绑定或 OpenCV，请先在 Ubuntu 主机安装：", exc)
        return 2
    if not os.path.exists(os.environ.get("CYCLONEDDS_URI", "").replace("file://", "")):
        print("提示：未检测到 CYCLONEDDS_URI 指向的文件，确认已 source/export 环境变量。")

    os.makedirs(args.out, exist_ok=True)
    topic = f"rt/camera/{args.camera}/image_depth"
    qos_config = {"reliability": "best_effort", "history_kind": "keep_last",
                  "history_depth": 5, "durability": "volatile"}
    counter = {"n": 0}
    t_start = time.time()

    def callback(msg):
        counter["n"] += 1
        raw = np.array(msg.data(), dtype=np.uint8)
        img = raw.view(np.uint16).reshape((msg.height(), msg.width()))
        valid = img[img > 0]
        stamp = f"{msg.header().stamp().sec()}_{msg.header().stamp().nanosec()}"
        vis = cv2.normalize(img, None, 0, 255, cv2.NORM_MINMAX, dtype=cv2.CV_8U)
        cv2.imwrite(os.path.join(args.out, f"{args.camera}_{stamp}.png"), cv2.applyColorMap(vis, cv2.COLORMAP_JET))
        stats = "no valid pixels"
        if valid.size:
            p = np.percentile(valid, [1, 5, 50, 95, 99])
            stats = (f"min={valid.min()} p1={p[0]:.0f} p5={p[1]:.0f} p50={p[2]:.0f} "
                     f"p95={p[3]:.0f} p99={p[4]:.0f} max={valid.max()} (raw units)")
        print(f"[{counter['n']}/{args.frames}] {msg.width()}x{msg.height()} enc={msg.encoding()} "
              f"bytes={len(msg.data())} | {stats}")
        print("   -> 请把 raw unit 换算成米（用已知距离物体标定：例如把书贴在 1 m 处看典型值）")

    middleware = dds.PyDDSMiddleware("config/dds_config.yaml")
    middleware.subscribeImage(topic, callback, qos_config)
    print(f"订阅 {topic}，等待 {args.frames} 帧（超时 {args.timeout} s）...")
    while counter["n"] < args.frames and time.time() - t_start < args.timeout:
        time.sleep(0.05)
    if counter["n"] == 0:
        print("没有收到深度帧：检查有线连接、CYCLONEDDS_URI 网卡名、cyclonedds ps 话题列表。")
        return 1
    print(f"完成，共 {counter['n']} 帧，PNG 已保存到 {args.out}/")
    print("请记录：实际分辨率、raw->米 标定、有效距离(米)、水平视场角（可用左右边缘读数估算，或查相机内参）。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
