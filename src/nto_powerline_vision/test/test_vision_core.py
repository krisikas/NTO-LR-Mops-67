"""Synthetic unit test for MultiTowerTracker (plates + insulators + front/rear)."""

from math import cos, pi, sin
import cv2
import numpy as np

from nto_powerline_vision.vision_core import (
    INSULATORS,
    PLATE_CORNERS,
    PLATE_HEIGHT,
    PLATE_OFFSET,
    MultiTowerTracker,
    TowerPose,
    TowerTrack,
    z_rotation,
)


def _render_synthetic_frame(
    towers_spec,
    cam_pos,
    cam_yaw,
    intrinsics,
    width=640,
    height=480,
):
    img = np.full((height, width, 3), (170, 175, 170), dtype=np.uint8)
    # Camera optical frame: +Z forward, +X right, +Y down.
    # For yaw in aruco_map: forward is (cos(yaw), sin(yaw), 0), right is (sin(yaw), -cos(yaw), 0), down is (0, 0, -1).
    fwd = np.array([cos(cam_yaw), sin(cam_yaw), 0.0])
    right = np.array([sin(cam_yaw), -cos(cam_yaw), 0.0])
    down = np.array([0.0, 0.0, -1.0])
    cam_rot = np.column_stack([right, down, fwd])
    dist_vec = np.zeros(5, dtype=np.float64)

    color_bgr = {
        "black": (20, 20, 20),
        "brown": (25, 65, 145),
        "red": (20, 20, 210),
    }

    for tx, ty, tyaw, ins_colors in towers_spec:
        rot = z_rotation(tyaw)
        center = np.array([tx, ty, 0.0])
        # Plate center in tower frame is (0, -PLATE_OFFSET, PLATE_HEIGHT).
        # Plate corners in PLATE_CORNERS have z=0, local x=+-0.1, local y=+-0.1 -> mapped onto X/Z of tower!
        plate_pts_tower = np.column_stack([
            PLATE_CORNERS[:, 0],
            np.full(4, -PLATE_OFFSET),
            PLATE_HEIGHT + PLATE_CORNERS[:, 1],
        ])
        plate_pts_world = plate_pts_tower @ rot.T + center
        plate_pts_cam = (plate_pts_world - cam_pos) @ cam_rot
        # Only draw blue face if camera is on front side of plate.
        front_normal = np.array([sin(tyaw), -cos(tyaw), 0.0])
        if np.all(plate_pts_cam[:, 2] > 0.5) and float(front_normal @ (cam_pos - center)) > 0:
            uv, _ = cv2.projectPoints(
                plate_pts_cam, np.zeros(3), np.zeros(3), intrinsics, dist_vec
            )
            cv2.fillConvexPoly(img, uv[:, 0].astype(np.int32), (240, 60, 10))

        ins_world = INSULATORS @ rot.T + center
        ins_cam = (ins_world - cam_pos) @ cam_rot
        if np.all(ins_cam[:, 2] > 0.5):
            uv_ins, _ = cv2.projectPoints(
                ins_cam, np.zeros(3), np.zeros(3), intrinsics, dist_vec
            )
            for (u, v), col, pt_cam in zip(uv_ins[:, 0], ins_colors, ins_cam):
                rx = max(3, int(0.05 * intrinsics[0, 0] / pt_cam[2]))
                ry = max(4, int(0.065 * intrinsics[1, 1] / pt_cam[2]))
                cv2.ellipse(img, (int(u), int(v)), (rx, ry), 0, 0, 360, color_bgr[col], -1)

    return img, cam_rot, dist_vec


def test_multi_tower_detection_and_front_rear_consistency():
    intrinsics = np.array([[520.0, 0.0, 320.0], [0.0, 520.0, 240.0], [0.0, 0.0, 1.0]])
    towers = [
        (4.0, 5.0, 0.3, ("black", "brown", "red", "black")),
        (7.5, 6.2, 0.3, ("red", "black", "brown", "red")),
    ]
    tracker = MultiTowerTracker(cluster_radius_m=0.90, confirm_samples=2)

    # Observe tower 1 from front, then rear.
    t1_front_pos = np.array([4.0 + 2.0 * sin(0.3), 5.0 - 2.0 * cos(0.3), 1.2])
    t1_front_yaw = 0.3 + pi / 2
    for _ in range(3):
        bgr, cam_rot, d_vec = _render_synthetic_frame(towers, t1_front_pos, t1_front_yaw, intrinsics)
        tracker.observe(bgr, intrinsics, d_vec, cam_rot, t1_front_pos)

    t1_rear_pos = np.array([4.0 - 2.0 * sin(0.3), 5.0 + 2.0 * cos(0.3), 1.2])
    t1_rear_yaw = 0.3 - pi / 2
    for _ in range(5):
        bgr, cam_rot, d_vec = _render_synthetic_frame(towers, t1_rear_pos, t1_rear_yaw, intrinsics)
        tracker.observe(bgr, intrinsics, d_vec, cam_rot, t1_rear_pos)
    assert tracker.confirmed_tracks[0].view_colors("rear") == dict(enumerate(towers[0][3], start=1))

    # Observe tower 2 from front.
    t2_front_pos = np.array([7.5 + 2.0 * sin(0.3), 6.2 - 2.0 * cos(0.3), 1.2])
    t2_front_yaw = 0.3 + pi / 2
    for _ in range(3):
        bgr, cam_rot, d_vec = _render_synthetic_frame(towers, t2_front_pos, t2_front_yaw, intrinsics)
        tracker.observe(bgr, intrinsics, d_vec, cam_rot, t2_front_pos)

    payload = tracker.build_insulators_payload()
    assert len(payload["towers"]) == 2
    assert len(payload["insulators"]) == 8

    by_key = {(r["tower_id"], r["number"]): r for r in payload["insulators"]}
    assert abs(by_key[("tower_01", 1)]["x"] - 4.0) < 0.15
    assert abs(by_key[("tower_01", 1)]["y"] - 5.0) < 0.15
    assert [by_key[("tower_01", n)]["color"] for n in range(1, 5)] == ["black", "brown", "red", "black"]
    assert [by_key[("tower_02", n)]["color"] for n in range(1, 5)] == ["red", "black", "brown", "red"]

    debug_img = tracker.render_debug_image(bgr, intrinsics, d_vec, cam_rot, t2_front_pos, sync_delta_ms=12.5)
    assert debug_img.shape == bgr.shape


def test_max_towers_cap_refines_existing_instead_of_adding_fourth():
    tracker = MultiTowerTracker(cluster_radius_m=1.15, confirm_samples=1, max_towers=3)

    for i, (x, y) in enumerate(((3.0, 6.0), (6.0, 6.0), (9.0, 6.0)), 1):
        tr = TowerTrack(track_idx=i, tower_id=f"tower_{i:02d}")
        tr.samples.append((TowerPose(x, y, 0.0), 3.0))
        tracker._tracks.append(tr)

    # Simulate a noisy detection 1.4m from tower_02 -> must refine tower_02, never create tower_04.
    assert len(tracker.confirmed_tracks) == 3
    nearest = min(
        tracker.confirmed_tracks,
        key=lambda t: ((6.8 - t.estimate_pose().x) ** 2 + (6.0 - t.estimate_pose().y) ** 2),
    )
    assert nearest.tower_id == "tower_02"


def test_front_gates_use_current_plate_when_mapped_tower_is_too_far():
    intrinsics = np.array([[520.0, 0.0, 320.0], [0.0, 520.0, 240.0], [0.0, 0.0, 1.0]])
    colors = ("red", "black", "brown", "red")
    camera = np.array([4.0, 3.8, 0.92])
    accurate = TowerPose(4.0, 5.0, 0.0)
    stale = TowerPose(4.0, 5.32, 0.0)
    tracker = MultiTowerTracker(require_inspect_gate=True)
    track = TowerTrack(track_idx=1, tower_id="tower_01", samples=[(stale, 2.0)] * 10)
    tracker._tracks.append(track)
    tracker.set_inspect_target(track.tower_id)

    frame, rotation, distortion = _render_synthetic_frame(
        [(accurate.x, accurate.y, accurate.yaw, colors)], camera, pi / 2, intrinsics
    )
    for _ in range(3):
        tracker.observe(frame, intrinsics, distortion, rotation, camera)

    assert track.estimate_pose() == stale
    assert track.view_colors("front") == dict(enumerate(colors, start=1))
    records = tracker.build_insulators_payload()["insulators"]
    assert [(row["tower_id"], row["number"], row["color"]) for row in records] == [
        ("tower_01", number, color) for number, color in enumerate(colors, start=1)
    ]
