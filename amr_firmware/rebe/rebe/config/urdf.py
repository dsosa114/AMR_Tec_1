"""
Vehicle geometry and sensor extrinsics from the vehicle URDF (Jetson A keeps the URDF).

The library's body frame is the REAR AXLE (x forward, y left). The AMR_Tec_1 URDF is a
SolidWorks export whose base_link has +Y FORWARD and +X to the RIGHT (not REP-103);
``vehicle_geometry_from_urdf`` finds the rear axle and the forward direction from the
wheel joints themselves, so any base orientation works:

    geom = vehicle_geometry_from_urdf("amr.urdf")         # wheelbase 1.40 m, ...
    zed  = extrinsics_in_body("amr.urdf", "ZED_link", geom)

Only the chain of joints from ``base_link`` to the sensor link is used; joint origins
(xyz + rpy) are composed in 3D and projected to the ground plane (x, y, yaw).
Movable joints are taken at their zero position.
"""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET

import numpy as np

from ..frenet import Extrinsics


def _rot(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


_XACRO_NS = "{http://www.ros.org/wiki/xacro}"


def _find_package(start, pkg: str):
    from pathlib import Path
    for d in [Path(start).resolve(), *Path(start).resolve().parents]:
        if d.name == pkg and (d / "package.xml").exists():
            return d
        cand = d / pkg
        if (cand / "package.xml").exists():
            return cand
    raise FileNotFoundError(f"package '{pkg}' not found above {start}")


def _xacro_eval(text: str, props: dict) -> str:
    """Replaces ${expr} (pi, math functions, simple properties) in an attribute value."""
    import re
    env = {k: getattr(math, k) for k in ("pi", "sin", "cos", "tan", "atan2", "sqrt", "radians", "degrees")}
    env.update(props)

    def ev(m):
        val = eval(m.group(1), {"__builtins__": {}}, env)
        return repr(float(val)) if isinstance(val, (int, float)) else str(val)
    return re.sub(r"\$\{([^}]*)\}", ev, text)


def load_robot(urdf_path: str):
    """
    Root element of a URDF, or of a .xacro using the subset found in
    AMR_Tec_1/amr_description: <xacro:include> with $(find pkg), parameter-less
    <xacro:macro>, <xacro:property> and ${...} expressions (pi, math functions).
    Anything else (macros with parameters, conditionals): run `xacro` first.
    """
    import copy
    import re
    from pathlib import Path
    macros: dict = {}
    props: dict = {}

    def expand(el, base_dir, out):
        for ch in list(el):
            tag = ch.tag if isinstance(ch.tag, str) else ""
            if tag == _XACRO_NS + "include":
                fn = re.sub(r"\$\(find ([^)]+)\)",
                            lambda m: str(_find_package(base_dir, m.group(1))), ch.get("filename"))
                inc = ET.parse(fn).getroot()
                expand(inc, Path(fn).parent, out)
            elif tag == _XACRO_NS + "macro":
                if ch.get("params", "").strip():
                    raise ValueError(f"xacro macro with parameters ({ch.get('name')}): run `xacro` first")
                macros[ch.get("name")] = ch
            elif tag == _XACRO_NS + "property":
                v = ch.get("value")
                try:
                    props[ch.get("name")] = float(_xacro_eval(v, props))
                except (TypeError, ValueError):
                    props[ch.get("name")] = v
            elif tag.startswith(_XACRO_NS):
                name = tag[len(_XACRO_NS):]
                if name not in macros:
                    raise ValueError(f"unsupported xacro element <xacro:{name}> in {base_dir}: run `xacro` first")
                expand(macros[name], base_dir, out)
            elif tag:
                new = ET.SubElement(out, ch.tag, {k: _xacro_eval(v, props) for k, v in ch.attrib.items()})
                new.text = ch.text
                expand(ch, base_dir, new)

    root = ET.parse(urdf_path).getroot()
    if not str(urdf_path).endswith(".xacro"):
        return root
    out = ET.Element("robot", {k: v for k, v in root.attrib.items()})
    expand(root, Path(urdf_path).parent, out)
    return out


def link_pose(urdf_path: str, link: str, base_link: str = "base_link") -> np.ndarray:
    """4x4 homogeneous pose of ``link`` in ``base_link``."""
    root = load_robot(urdf_path)
    parent_of = {}
    for j in root.findall("joint"):
        child = j.find("child").get("link")
        parent = j.find("parent").get("link")
        org = j.find("origin")
        xyz = [float(v) for v in (org.get("xyz", "0 0 0") if org is not None else "0 0 0").split()]
        rpy = [float(v) for v in (org.get("rpy", "0 0 0") if org is not None else "0 0 0").split()]
        T = np.eye(4)
        T[:3, :3] = _rot(*rpy)
        T[:3, 3] = xyz
        parent_of[child] = (parent, T)
    T = np.eye(4)
    cur = link
    while cur != base_link:
        if cur not in parent_of:
            raise KeyError(f"no joint chain from '{base_link}' to '{link}' in {urdf_path}")
        parent, Tj = parent_of[cur]
        T = Tj @ T
        cur = parent
    return T


def extrinsics_from_urdf(urdf_path: str, link: str, base_link: str = "base_link",
                         base_in_rear_axle=(0.0, 0.0, 0.0)) -> Extrinsics:
    """Planar extrinsics (x, y, yaw) of ``link`` in the rear-axle body frame."""
    T = link_pose(urdf_path, link, base_link)
    x, y = T[0, 3], T[1, 3]
    yaw = math.atan2(T[1, 0], T[0, 0])
    bx, by, byaw = base_in_rear_axle
    c, s = math.cos(byaw), math.sin(byaw)
    return Extrinsics(bx + c * x - s * y, by + s * x + c * y, byaw + yaw)


def link_height(urdf_path: str, link: str, base_link: str = "base_link", base_height: float = 0.0) -> float:
    """Height of ``link`` above the ground, given the height of ``base_link`` above the ground."""
    return base_height + float(link_pose(urdf_path, link, base_link)[2, 3])


# ------------------------------------------------------------------ vehicle geometry
from dataclasses import dataclass


@dataclass
class UrdfGeometry:
    wheelbase: float
    track_front: float
    track_rear: float
    wheel_radius: float            # height of the wheel centers above the ground link
    base_in_rear_axle: tuple       # (x, y, yaw) of ``ground_link`` in the rear-axle body frame
    ground_link: str
    forward_yaw_in_base: float     # direction of travel expressed in ground_link [rad]


def _joint_children(urdf_path: str) -> dict:
    root = load_robot(urdf_path)
    return {j.get("name"): j.find("child").get("link") for j in root.findall("joint")}


def vehicle_geometry_from_urdf(urdf_path: str,
                               front_joints=("front_left_wheel_joint", "front_right_wheel_joint"),
                               rear_joints=("rear_left_wheel_joint", "rear_right_wheel_joint"),
                               ground_link: str = "base_footprint") -> UrdfGeometry:
    """Rear axle = midpoint of the rear wheels; forward = from the rear to the front axle midpoint."""
    child = _joint_children(urdf_path)
    pos = lambda j: link_pose(urdf_path, child[j], ground_link)[:3, 3]
    fl, fr = (pos(j) for j in front_joints)
    rl, rr = (pos(j) for j in rear_joints)
    rear, front = 0.5 * (rl + rr), 0.5 * (fl + fr)
    fwd = front[:2] - rear[:2]
    yaw_f = math.atan2(fwd[1], fwd[0])
    c, s = math.cos(-yaw_f), math.sin(-yaw_f)
    ox, oy = -rear[0], -rear[1]                       # ground-link origin relative to the rear axle
    base = (c * ox - s * oy, s * ox + c * oy, -yaw_f)
    return UrdfGeometry(float(np.hypot(*fwd)), float(np.linalg.norm((fl - fr)[:2])),
                        float(np.linalg.norm((rl - rr)[:2])), float(rear[2]), base, ground_link, yaw_f)


def extrinsics_in_body(urdf_path: str, link: str, geom: UrdfGeometry, lateral_offset: float = 0.0,
                       data_yaw: float | None = None) -> Extrinsics:
    """
    Planar pose of ``link`` in the rear-axle body frame.

    data_yaw: yaw of the sensor's DATA frame in the body frame. In the AMR_Tec_1 URDF the
    sensor links have rpy = 0 and inherit the CAD axes of base_link (+x to the right), but
    the ZED SDK and the Velodyne driver publish with x forward -> pass data_yaw=0.0.
    None = use the link's own orientation from the URDF.
    lateral_offset: added along the sensor's +y (left), e.g. +0.06 m for the ZED 2i left
    lens (the ZED SDK measures from the left camera; the URDF link is the camera center).
    """
    e = extrinsics_from_urdf(urdf_path, link, geom.ground_link, geom.base_in_rear_axle)
    if data_yaw is not None:
        e = Extrinsics(e.x, e.y, float(data_yaw))
    if lateral_offset:
        e = Extrinsics(e.x - lateral_offset * math.sin(e.yaw), e.y + lateral_offset * math.cos(e.yaw), e.yaw)
    return e


def height_above_ground(urdf_path: str, link: str, ground_link: str = "base_footprint") -> float:
    return float(link_pose(urdf_path, link, ground_link)[2, 3])
