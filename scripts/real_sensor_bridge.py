"""ROS2 -> our own server bridge for the real robot's MID-360 point cloud.

This process ONLY reads the raw lidar driver topic (ROS2), converts the 3D
points into a 360-bin 2D scan in the robot base_link XY plane (using the
robot's static laser mount TF) and POSTs it to our own server
(``/api/sensor/scan``) where OUR mapping and perception code consumes it.
The official SLAM / navigation nodes / maps are never used.

The lidar topic type is detected automatically from the ROS graph: both
``sensor_msgs/msg/PointCloud2`` and Livox ``CustomMsg`` (livox_ros_driver2 or
livox_ros_driver) are supported.

Run on the robot Ubuntu with the SYSTEM python3 (ROS2 Humble) in a second SSH tab:

    source /opt/ros/humble/setup.bash
    source ~/robot_controller_release/ros2_packages/setup.bash
    /usr/bin/python3 ~/explorer-patrol-linux/explorer-patrol/scripts/real_sensor_bridge.py \
        --url http://127.0.0.1:8765/api/sensor/scan

Add ``--dry-run`` to only print scan statistics without posting.
"""
from __future__ import annotations

import argparse
import base64
import json
import math
import sys
import time
import urllib.request
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from patrol.real_sensors import (  # noqa: E402
    BASE_LINK_GROUND_Z, LASER_TF, base_points_to_cloud, base_points_to_scan, lidar_points_to_base,
)

DTYPE_MAP = {1: np.int8, 2: np.uint8, 3: np.int16, 4: np.uint16,
             5: np.int32, 6: np.uint32, 7: np.float32, 8: np.float64}


def pointcloud2_to_xyz(msg) -> np.ndarray:
    """Parse a sensor_msgs/PointCloud2 (any field layout with float x/y/z) to (N,3) metres."""
    names = {}
    for f in msg.fields:
        names[f.name] = (int(f.offset), DTYPE_MAP.get(int(f.datatype), np.float32))
    if not all(k in names for k in ("x", "y", "z")):
        return np.empty((0, 3), dtype=np.float64)
    dtype = np.dtype({
        "names": ["x", "y", "z"],
        "formats": [names["x"][1], names["y"][1], names["z"][1]],
        "offsets": [names["x"][0], names["y"][0], names["z"][0]],
        "itemsize": int(msg.point_step),
    })
    n = int(msg.width) * int(msg.height)
    if n <= 0 or int(msg.point_step) <= 0:
        return np.empty((0, 3), dtype=np.float64)
    arr = np.frombuffer(bytes(msg.data), dtype=dtype, count=n)
    xyz = np.column_stack([arr["x"], arr["y"], arr["z"]]).astype(np.float64)
    good = np.isfinite(xyz).all(axis=1) & ((xyz ** 2).sum(axis=1) > 1e-6)
    return xyz[good]


def livox_custom_to_xyz(msg) -> np.ndarray:
    """Parse a Livox CustomMsg (points: [{x,y,z,...}]) to (N,3) metres (auto mm->m)."""
    pts = getattr(msg, "points", None)
    if not pts:
        return np.empty((0, 3), dtype=np.float64)
    xyz = np.array([[float(p.x), float(p.y), float(p.z)] for p in pts], dtype=np.float64)
    good = np.isfinite(xyz).all(axis=1) & ((xyz ** 2).sum(axis=1) > 1e-6)
    xyz = xyz[good]
    if xyz.shape[0] == 0:
        return xyz
    # Livox CustomMsg may carry millimetres in some driver versions -> auto convert
    if float(np.median(np.linalg.norm(xyz, axis=1))) > 100.0:
        xyz = xyz / 1000.0
    return xyz


def main() -> int:
    ap = argparse.ArgumentParser(description="MID-360 point cloud -> our 2D scan bridge")
    ap.add_argument("--topic", default="/livox_Lidar_node/xyz/pointcloud")
    ap.add_argument("--url", default="http://127.0.0.1:8765/api/sensor/scan")
    ap.add_argument("--n-bins", type=int, default=360)
    ap.add_argument("--range-max", type=float, default=8.0)
    ap.add_argument("--min-height", type=float, default=0.20)
    ap.add_argument("--max-height", type=float, default=1.4)
    ap.add_argument("--min-interval", type=float, default=0.12, help="min seconds between posts")
    # 3D point cloud (for our own 3D mapping / height map) -> /api/sensor/cloud
    ap.add_argument("--cloud-url", default=None,
                    help="默认由 --url 推导（.../api/sensor/scan -> .../api/sensor/cloud）")
    ap.add_argument("--no-cloud", action="store_true", help="只发 2D 扫描，不发 3D 点云")
    ap.add_argument("--cloud-interval", type=float, default=0.35, help="3D 点云发送间隔（约 3 Hz）")
    ap.add_argument("--cloud-voxel", type=float, default=0.08, help="点云体素抽稀尺寸 m")
    ap.add_argument("--cloud-max-points", type=int, default=6000, help="每帧点云最多点数")
    ap.add_argument("--cloud-range", type=float, default=6.0, help="点云最大距离 m")
    ap.add_argument("--cloud-min-height", type=float, default=-0.05, help="点云最低离地高度 m（含地面）")
    ap.add_argument("--cloud-max-height", type=float, default=1.6, help="点云最高离地高度 m")
    ap.add_argument("--dry-run", action="store_true")
    args = ap.parse_args()
    cloud_url = args.cloud_url or (args.url.rsplit("/", 1)[0] + "/cloud")

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data

    mount = dict(LASER_TF)

    class Bridge(Node):
        def __init__(self):
            super().__init__("explorer_scan_bridge")
            self.subs = []
            self.ready = False
            self.convert = None
            self.last_post = 0.0
            self.last_cloud_post = 0.0
            self.frames = 0
            self.posts = 0
            self.errors = 0
            self.cloud_posts = 0
            self.cloud_errors = 0
            self.last_cloud_n = 0
            self.last_n = 0
            self.last_valid = 0
            self.last_type = ""
            self.create_timer(0.5, self._setup)
            self.create_timer(2.0, self._log_tick)
            self.get_logger().info(f"waiting for ROS topic type of {args.topic}; dry_run={args.dry_run}")

        # ---------------- topic type detection + subscriptions
        def _setup(self):
            if self.ready:
                return
            graph = dict(self.get_topic_names_and_types())
            types = graph.get(args.topic)
            if not types:
                # also try without/with trailing variations and print candidates once in a while
                cands = [(n, t) for n, t in graph.items() if "pointcloud" in n.lower() or "livox" in n.lower()]
                if cands and int(time.monotonic() * 2) % 10 == 0:
                    self.get_logger().info(f"{args.topic} not found yet; graph candidates: {cands[:8]}")
                return
            type_str = ",".join(types)
            self.last_type = type_str
            self.get_logger().info(f"detected {args.topic} type: {types}")
            if any("PointCloud2" in t for t in types):
                from sensor_msgs.msg import PointCloud2
                self.subs.append(self.create_subscription(PointCloud2, args.topic, self._cb_pc2, qos_profile_sensor_data))
                self.subs.append(self.create_subscription(PointCloud2, args.topic, self._cb_pc2, 10))
                self.convert = pointcloud2_to_xyz
                self.ready = True
                self.get_logger().info("subscribed as sensor_msgs/PointCloud2 (best_effort + reliable)")
            elif any("CustomMsg" in t or "LivoxPointcloud" in t or t.startswith("custom_msg") for t in types):
                cls = None
                for mod, name in (("custom_msg.msg", "LivoxPointcloud"),
                                  ("livox_ros_driver2.msg", "CustomMsg"),
                                  ("livox_ros_driver.msg", "CustomMsg")):
                    try:
                        cls = getattr(__import__(mod, fromlist=[name]), name)
                        break
                    except Exception:
                        continue
                if cls is None:
                    self.get_logger().error(f"custom pointcloud type {types} but its python module is not importable")
                    self.ready = True
                    return
                self.subs.append(self.create_subscription(cls, args.topic, self._cb_custom, qos_profile_sensor_data))
                self.subs.append(self.create_subscription(cls, args.topic, self._cb_custom, 10))
                self.convert = livox_custom_to_xyz
                self.ready = True
                self.get_logger().info(f"subscribed as {cls.__module__}.{cls.__name__}")
            else:
                self.get_logger().error(f"unsupported topic type(s): {types}")
                self.ready = True

        # ---------------- callbacks
        def _cb_pc2(self, msg):
            self._handle(msg, self.convert(msg))

        def _cb_custom(self, msg):
            self._handle(msg, self.convert(msg))

        def _log_tick(self):
            self.get_logger().info(
                f"frames={self.frames} posted={self.posts} errors={self.errors} "
                f"last_xyz={self.last_n} valid_bins={self.last_valid}/{args.n_bins} "
                f"cloud_posts={self.cloud_posts} cloud_pts={self.last_cloud_n} "
                f"cloud_errors={self.cloud_errors} type={self.last_type}")

        def _handle(self, msg, xyz):
            now = time.monotonic()
            self.frames += 1
            if now - self.last_post < args.min_interval:
                return
            self.last_post = now
            try:
                self.last_n = int(xyz.shape[0])
                if self.frames <= 3:
                    sample = xyz[:2].round(3).tolist() if self.last_n else []
                    self.get_logger().info(f"first cloud: xyz={self.last_n} sample={sample}")
                base = lidar_points_to_base(xyz, mount=mount)
                scan = base_points_to_scan(
                    base, n_bins=args.n_bins, range_max=args.range_max,
                    min_height=args.min_height, max_height=args.max_height,
                    ground_z=BASE_LINK_GROUND_Z)
                valid = np.isfinite(scan)
                self.last_valid = int(valid.sum())
                # 3D cloud (wider height band including the floor) -> our server
                cloud = None
                if not args.no_cloud and (now - self.last_cloud_post >= args.cloud_interval):
                    cloud = base_points_to_cloud(
                        base, range_max=args.cloud_range, min_height=args.cloud_min_height,
                        max_height=args.cloud_max_height, ground_z=BASE_LINK_GROUND_Z,
                        voxel=args.cloud_voxel, max_points=args.cloud_max_points)
                    self.last_cloud_n = int(cloud.shape[0])
                if args.dry_run:
                    if self.last_valid:
                        r = scan[valid]
                        self.get_logger().info(
                            f"DRY xyz={self.last_n} valid={self.last_valid} "
                            f"range min={float(r.min()):.2f} med={float(np.median(r)):.2f} max={float(r.max()):.2f} "
                            f"cloud_pts={self.last_cloud_n}")
                    return
                payload = {
                    "ranges": [None if not np.isfinite(v) else round(float(v), 3) for v in scan],
                    "angle_min": -math.pi,
                    "angle_increment": 2.0 * math.pi / args.n_bins,
                    "range_max": args.range_max,
                    "source": "livox_mid360",
                }
                data = json.dumps(payload).encode("utf-8")
                req = urllib.request.Request(args.url, data=data,
                                             headers={"Content-Type": "application/json"})
                with urllib.request.urlopen(req, timeout=1.0) as resp:
                    resp.read()
                self.posts += 1
                if cloud is not None and cloud.shape[0]:
                    self.last_cloud_post = now
                    try:
                        cpayload = {
                            "points_b64": base64.b64encode(cloud.astype("<f4").tobytes()).decode("ascii"),
                            "count": int(cloud.shape[0]),
                            "frame": "base_link",
                            "source": "livox_mid360",
                        }
                        creq = urllib.request.Request(
                            cloud_url, data=json.dumps(cpayload).encode("utf-8"),
                            headers={"Content-Type": "application/json"})
                        with urllib.request.urlopen(creq, timeout=1.0) as resp:
                            resp.read()
                        self.cloud_posts += 1
                    except Exception as cexc:
                        self.cloud_errors += 1
                        if self.cloud_errors <= 5 or self.cloud_errors % 50 == 0:
                            self.get_logger().warn(f"cloud post error: {cexc}")
            except Exception as exc:  # keep node alive even if server is down
                self.errors += 1
                if self.errors <= 5 or self.errors % 50 == 0:
                    self.get_logger().warn(f"bridge error: {exc}")

    rclpy.init()
    node = Bridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
