"""Verify world_parser extracts 196 ArUco markers and 8 power line wires."""

from pathlib import Path

from nto_powerline_web.world_parser import load_aruco_markers, load_wires_from_world


def test_parse_nto_aruco_and_world_wires():
    repo_root = Path(__file__).resolve().parents[3]
    markers = load_aruco_markers(repo_root / "config/nto_aruco.yaml")
    wires = load_wires_from_world(repo_root / "worlds/nto_world.sdf")
    assert len(markers) == 196
    assert len(wires) == 8
    assert all(w["span"] in (1, 2) and 1 <= w["number"] <= 4 for w in wires)
