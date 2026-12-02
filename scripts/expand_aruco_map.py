"""Extend the stock Clover2 marker texture and map in the Dev Container."""

from copy import deepcopy
from pathlib import Path

import cv2
import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory


def main():
    project = Path(__file__).resolve().parents[1]
    stock = Path(get_package_share_directory("clover2_gz_sim"))
    stock_map = Path(get_package_share_directory("clover2_map")) / "map/simulation.yaml"
    description = yaml.safe_load(stock_map.read_text())
    image = cv2.imread(str(stock / "models/aruco_plane/aruco_grid.png"))
    if image is None or image.shape[:2] != (3400, 3400):
        raise ValueError("Expected the stock 3400 × 3400 Clover2 marker texture")
    expanded = np.full((13600, 13600, 3), 255, np.uint8)
    expanded[:image.shape[0], :image.shape[1]] = image

    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_1000)
    draw_marker = getattr(cv2.aruco, "generateImageMarker", None)
    if draw_marker is None:
        draw_marker = cv2.aruco.drawMarker

    template = description["markers"][0]
    # Extend each square in order so existing marker IDs stay fixed.
    for old_side, new_side in ((4, 7), (7, 14)):
        positions = (
            (x, y) for x in range(new_side) for y in range(new_side)
            if x >= old_side or y >= old_side
        )
        for x, y in positions:
            marker_id = len(description["markers"])
            # The stock texture maps rows to map X and columns to map Y.
            top, left = 20 + 1000 * x, 20 + 1000 * y
            drawn = draw_marker(dictionary, marker_id, 360)
            expanded[top:top + 360, left:left + 360] = drawn[:, :, None]
            marker = deepcopy(template)
            marker["id"] = marker_id
            marker["frame_id"] = f"map_aruco_{marker_id}"
            marker["pose"].update(x=x, y=y)
            description["markers"].append(marker)

    texture = project / "models/nto_aruco/aruco_grid.png"
    texture.parent.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(texture), expanded):
        raise OSError(f"Could not write {texture}")
    (project / "config/nto_aruco.yaml").write_text(
        yaml.safe_dump(description, sort_keys=False)
    )


if __name__ == "__main__":
    main()
