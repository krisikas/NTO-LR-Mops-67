"""Verify the ArUco navigation map contains 196 markers."""

from pathlib import Path

from nto_powerline_web.world_parser import load_aruco_markers


def test_parse_nto_aruco():
    repo_root = Path(__file__).resolve().parents[3]
    markers = load_aruco_markers(repo_root / "config/nto_aruco.yaml")
    assert len(markers) == 196
