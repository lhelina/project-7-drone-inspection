"""Shared geometry for the inspection worlds.

Everything is computed from config/worlds.yaml, so the SDF worlds, the
baseline and the evaluator always agree on where the tags are.

World frame is ENU, units are SI, angles are radians (the YAML uses degrees).
"""
import math
import os

import numpy as np
import yaml

FACES = {"+x": (1.0, 0.0), "-x": (-1.0, 0.0), "+y": (0.0, 1.0), "-y": (0.0, -1.0)}
PACKAGE = "inspection_world"


def package_dir():
    """Installed share directory, or the source directory when not installed."""
    try:
        from ament_index_python.packages import get_package_share_directory
        return get_package_share_directory(PACKAGE)
    except Exception:
        return os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def config_path():
    return os.path.join(package_dir(), "config", "worlds.yaml")


def load_config(path=None):
    with open(path or config_path()) as f:
        return yaml.safe_load(f)


def resolve_world(cfg, name):
    """Accept a world name ('bridge_pier') or a scenario name ('pier')."""
    if name in cfg["worlds"]:
        return name
    if name in cfg.get("scenarios", {}):
        return cfg["scenarios"][name]["world"]
    choices = sorted(cfg["worlds"]) + sorted(cfg.get("scenarios", {}))
    raise KeyError(f"unknown world or scenario '{name}', choose from {choices}")


def get_world(cfg, name):
    return cfg["worlds"][resolve_world(cfg, name)]


def tag_points(cfg, world):
    """One dict per tag, in visiting order.

    id        AprilTag 36h11 id
    centre    tag centre on the structure surface (np.array, m)
    normal    outward unit normal of the surface at the tag
    standoff  where the drone's base_link must hold while capturing
    yaw       drone heading at the standoff, facing the tag (rad)
    """
    if isinstance(world, str):
        world = get_world(cfg, world)
    common = cfg["common"]
    s = world["structure"]
    d = common["standoff_distance"]
    cam_z = common["camera_offset"][2]
    out = []
    for t in world["tags"]:
        if s["type"] == "cylinder":
            a = math.radians(t["angle_deg"])
            n = np.array([math.cos(a), math.sin(a), 0.0])
            centre = n * s["radius"] + np.array([0.0, 0.0, t["z"]])
        elif s["type"] == "box":
            nx, ny = FACES[t["face"]]
            n = np.array([nx, ny, 0.0])
            right = np.cross([0.0, 0.0, 1.0], n)   # viewer's right, facing the tag
            depth = s["size_x"] / 2 if nx else s["size_y"] / 2
            centre = n * depth + right * t.get("offset", 0.0) + np.array([0.0, 0.0, t["z"]])
        else:
            raise ValueError(f"unknown structure type {s['type']}")
        standoff = centre + n * d - np.array([0.0, 0.0, cam_z])
        out.append({
            "id": int(t["id"]),
            "centre": centre,
            "normal": n,
            "standoff": standoff,
            "yaw": math.atan2(-n[1], -n[0]),
        })
    return out


def clearance(world, pos):
    """Distance in metres from a point to the structure surface (0 inside)."""
    s = world["structure"]
    x, y, z = float(pos[0]), float(pos[1]), float(pos[2])
    dz = max(z - s["height"], 0.0) + max(-z, 0.0)
    if s["type"] == "cylinder":
        dh = max(math.hypot(x, y) - s["radius"], 0.0)
    else:
        dh = math.hypot(max(abs(x) - s["size_x"] / 2, 0.0),
                        max(abs(y) - s["size_y"] / 2, 0.0))
    return math.hypot(dh, dz)


def footprint(world, n=120):
    """Closed (x, y) outline of the structure, for plots."""
    s = world["structure"]
    if s["type"] == "cylinder":
        a = np.linspace(0, 2 * math.pi, n)
        return s["radius"] * np.cos(a), s["radius"] * np.sin(a)
    hx, hy = s["size_x"] / 2, s["size_y"] / 2
    return np.array([hx, -hx, -hx, hx, hx]), np.array([hy, hy, -hy, -hy, hy])


def safety_outline(world, margin, n=240):
    """Closed (x, y) outline at 'margin' metres from the structure, for plots."""
    s = world["structure"]
    if s["type"] == "cylinder":
        a = np.linspace(0, 2 * math.pi, n)
        r = s["radius"] + margin
        return r * np.cos(a), r * np.sin(a)
    hx, hy = s["size_x"] / 2, s["size_y"] / 2
    xs, ys = [], []
    corners = [(hx, hy, 0.0), (-hx, hy, 0.5 * math.pi),
               (-hx, -hy, math.pi), (hx, -hy, 1.5 * math.pi)]
    for cx, cy, a0 in corners:
        for a in np.linspace(a0, a0 + 0.5 * math.pi, n // 4):
            xs.append(cx + margin * math.cos(a))
            ys.append(cy + margin * math.sin(a))
    xs.append(xs[0])
    ys.append(ys[0])
    return np.array(xs), np.array(ys)


def spawn_pose(cfg):
    d = cfg["common"]["drone"]
    return np.array(d["spawn"], float), math.radians(d["spawn_yaw_deg"])
