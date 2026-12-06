"""Load the ArUco navigation map for the web panel."""

from pathlib import Path

import yaml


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
