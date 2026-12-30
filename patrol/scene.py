"""Build a runtime MuJoCo scene: official Dobot quad model + arena boxes + mocap obstacles."""
from __future__ import annotations

from pathlib import Path
from typing import Sequence
from xml.sax.saxutils import escape

from .arena import DYNAMIC_OBSTACLES, STATIC_BOXES, Box, DynamicObstacle
from .config import ASSETS, CAM_MOUNT_XYZ, DOBOT_XML

STATIC_PREFIX = "arena_"
DYNAMIC_PREFIX = "dyn_"
CAM_SITE = "depth_cam"


def arena_fragment(boxes: Sequence[Box] = STATIC_BOXES,
                   dynamic: Sequence[DynamicObstacle] = DYNAMIC_OBSTACLES) -> str:
    """XML fragment with the static arena boxes and mocap dynamic obstacles."""
    extra = ['<!-- ==== generated arena ==== -->']
    palette = ["0.55 0.58 0.65 1", "0.50 0.54 0.62 1", "0.62 0.60 0.55 1"]
    for i, b in enumerate(boxes):
        color = palette[i % len(palette)]
        if b.name.startswith("ramp"):
            color = "0.62 0.47 0.30 1"
        elif b.name.startswith("stair"):
            color = "0.74 0.64 0.46 1"
        elif b.name.startswith("arch"):
            color = "0.45 0.48 0.56 1"
        elif b.name.startswith("block"):
            color = "0.58 0.42 0.42 1"
        z = b.z0 + b.height / 2.0
        rot = ""
        if any(abs(v) > 1e-6 for v in b.euler):
            rot = f' euler="{b.euler[0]:.4f} {b.euler[1]:.4f} {b.euler[2]:.4f}"'
        extra.append(
            f'<geom name="{STATIC_PREFIX}{escape(b.name)}" type="box" '
            f'pos="{b.cx:.4f} {b.cy:.4f} {z:.4f}" size="{b.sx / 2:.4f} {b.sy / 2:.4f} {b.height / 2:.4f}" '
            f'{rot} rgba="{color}"/>'
        )
    for ob in dynamic:
        x0, y0 = ob.position_at(0.0)
        extra.append(
            f'<body name="{DYNAMIC_PREFIX}{escape(ob.name)}" mocap="true" pos="{x0:.4f} {y0:.4f} {ob.height / 2:.4f}">'
            f'<geom name="{DYNAMIC_PREFIX}{escape(ob.name)}_geom" type="cylinder" '
            f'size="{ob.radius:.4f} {ob.height / 2:.4f}" rgba="0.92 0.30 0.22 1"/>'
            f'</body>'
        )
    return "\n    ".join(extra)


def build_arena_only_xml(out_path: Path, boxes: Sequence[Box] = STATIC_BOXES,
                         dynamic: Sequence[DynamicObstacle] = DYNAMIC_OBSTACLES) -> Path:
    """Lightweight MJCF with only the arena (no robot/meshes) — used by mapping unit tests."""
    out = Path(out_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(f"<mujoco><worldbody>\n    {arena_fragment(boxes, dynamic)}\n</worldbody></mujoco>\n",
                   encoding="utf-8")
    return out


def build_scene_xml(
    boxes: Sequence[Box] = STATIC_BOXES,
    dynamic: Sequence[DynamicObstacle] = DYNAMIC_OBSTACLES,
    out_path: Path | None = None,
) -> Path:
    """Insert arena geoms, mocap obstacles and the depth-camera site into the robot XML."""
    text = DOBOT_XML.read_text(encoding="utf-8")

    cam_xml = f'<site name="{CAM_SITE}" pos="{CAM_MOUNT_XYZ[0]} {CAM_MOUNT_XYZ[1]} {CAM_MOUNT_XYZ[2]}" size="0.02" rgba="0 0.9 1 0.6"/>'
    imu_tag = '<site name="imu" pos="0 0 0"/>'
    if imu_tag not in text:
        raise RuntimeError("dobot_quad.xml: imu site not found; model layout changed?")
    text = text.replace(imu_tag, imu_tag + "\n      " + cam_xml, 1)

    extra_xml = arena_fragment(boxes, dynamic)
    if "</worldbody>" not in text:
        raise RuntimeError("dobot_quad.xml: </worldbody> not found")
    text = text.replace("</worldbody>", "    " + extra_xml + "\n  </worldbody>", 1)

    out = Path(out_path) if out_path else ASSETS / "runtime_scene.xml"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(text, encoding="utf-8")
    return out
