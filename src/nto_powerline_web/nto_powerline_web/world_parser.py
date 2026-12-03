"""Parse aruco_map YAML and wire geometry from Gazebo world SDF for web map display."""

from math import cos, sin
from pathlib import Path
from xml.etree import ElementTree as ET

import yaml


def gazebo_to_aruco(gx: float, gy: float) -> tuple[float, float]:
    return -gx - 0.2, -gy - 0.2


def load_aruco_markers(yaml_path: Path) -> list[dict]:
    if not yaml_path.is_file():
        return []
    data = yaml.safe_load(yaml_path.read_text()) or {}
    markers = []
    for item in data.get("markers", []):
        pose = item.get("pose", {})
        markers.append({
            "id": int(item.get("id", -1)),
            "x": float(pose.get("x", 0.0)),
            "y": float(pose.get("y", 0.0)),
            "size": float(item.get("size", data.get("default_size", 0.36))),
        })
    return markers


def load_wires_from_world(world_sdf_path: Path) -> list[dict]:
    """Extract wire_span_* visual segments directly from the Gazebo world SDF."""
    if not world_sdf_path.is_file():
        return []
    tree = ET.parse(world_sdf_path)
    world = tree.getroot().find("world")
    if world is None:
        return []

    wires = []
    for model in world.findall("model"):
        name = model.get("name", "")
        if not name.startswith("wire_span_"):
            continue
        parts = name.split("_")
        span = int(parts[2]) if len(parts) >= 4 and parts[2].isdigit() else 0
        number = int(parts[3]) if len(parts) >= 4 and parts[3].isdigit() else 0

        segments = []
        for visual in model.findall(".//visual"):
            pose_el = visual.find("pose")
            size_el = visual.find("./geometry/box/size")
            if pose_el is None or size_el is None or not pose_el.text or not size_el.text:
                continue
            px, py, pz, _roll, pitch, yaw = (float(v) for v in pose_el.text.split())
            length = float(size_el.text.split()[0])
            half_xy = 0.5 * length * cos(pitch)
            dx, dy = half_xy * cos(yaw), half_xy * sin(yaw)
            ax1, ay1 = gazebo_to_aruco(px - dx, py - dy)
            ax2, ay2 = gazebo_to_aruco(px + dx, py + dy)
            segments.append({
                "x1": round(ax1, 4),
                "y1": round(ay1, 4),
                "x2": round(ax2, 4),
                "y2": round(ay2, 4),
                "z": round(pz, 4),
            })
        if segments:
            wires.append({
                "name": name,
                "span": span,
                "number": number,
                "from": {"x": segments[0]["x1"], "y": segments[0]["y1"]},
                "to": {"x": segments[-1]["x2"], "y": segments[-1]["y2"]},
                "segments": segments,
            })
    return wires
