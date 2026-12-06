"""Multi-tower power line detection and insulator classification."""

from collections import defaultdict
from dataclasses import dataclass, field
from math import atan2, cos, hypot, sin

import cv2
import numpy as np


PLATE_HALF = 0.10
PLATE_HEIGHT = 0.60
PLATE_OFFSET = 0.24215
PLATE_CORNERS = np.array([
    [-PLATE_HALF, PLATE_HALF, 0.0],
    [PLATE_HALF, PLATE_HALF, 0.0],
    [PLATE_HALF, -PLATE_HALF, 0.0],
    [-PLATE_HALF, -PLATE_HALF, 0.0],
], dtype=np.float64)

# Local insulator ceramic centers in tower frame: 1..4 (front -Y, +X right).
INSULATORS = np.array([
    [0.60, 0.0, 1.068],
    [-0.60, 0.0, 1.068],
    [-0.60, 0.0, 0.768],
    [0.60, 0.0, 0.768],
], dtype=np.float64)

# In the plate's PnP frame, +Y is up and +Z points out of the blue face.
INSULATORS_FROM_PLATE = np.column_stack((
    INSULATORS[:, 0], INSULATORS[:, 2] - PLATE_HEIGHT, -INSULATORS[:, 1] - PLATE_OFFSET,
))

STATES = {
    "black": "Исправен",
    "brown": "Износ",
    "red": "Дефект",
}

DRAW_COLORS_BGR = {
    "black": (220, 220, 220),
    "brown": (45, 130, 230),
    "red": (40, 40, 245),
    None: (140, 140, 140),
}


@dataclass(frozen=True)
class TowerPose:
    x: float
    y: float
    yaw: float

    @property
    def front_normal(self) -> np.ndarray:
        """Unit 2D vector pointing out from the blue plate (-Y local)."""
        return np.array([sin(self.yaw), -cos(self.yaw)], dtype=np.float64)


@dataclass
class PlateDetection:
    pose: TowerPose
    plate_world: np.ndarray
    distance: float
    reprojection_px: float
    corners: np.ndarray
    score: float
    rotation_cam: np.ndarray
    translation_cam: np.ndarray


@dataclass
class ColorGate:
    tower_id: str
    number: int
    bounds: tuple[int, int, int, int]
    scores: dict[str, float]
    threshold: float
    color: str | None


@dataclass
class TowerTrack:
    track_idx: int
    tower_id: str | None = None
    samples: list[tuple[TowerPose, float]] = field(default_factory=list)
    votes: dict[str, dict[int, dict[str, float]]] = field(
        default_factory=lambda: {
            "front": {n: defaultdict(float) for n in range(1, 5)},
            "angle": {n: defaultdict(float) for n in range(1, 5)},
            "rear": {n: defaultdict(float) for n in range(1, 5)},
        }
    )
    front_frames: int = 0
    rear_frames: int = 0

    def estimate_pose(self) -> TowerPose | None:
        if not self.samples:
            return None
        close = [(p, d) for p, d in self.samples if d <= 3.1]
        subset = close if len(close) >= 3 else self.samples
        arr = np.array([(p.x, p.y, p.yaw) for p, _ in subset], dtype=np.float64)
        med_xy = np.median(arr[:, :2], axis=0)
        inliers = arr[np.linalg.norm(arr[:, :2] - med_xy, axis=1) <= 0.28]
        if len(inliers) == 0:
            inliers = arr
        xy = np.median(inliers[:, :2], axis=0)
        yaw = atan2(float(np.sin(inliers[:, 2]).sum()), float(np.cos(inliers[:, 2]).sum()))
        return TowerPose(float(xy[0]), float(xy[1]), yaw)

    def view_colors(self, view: str, min_weight: float = 0.25) -> dict[int, str]:
        result = {}
        for number in range(1, 5):
            bucket = self.votes[view][number]
            if not bucket:
                continue
            best_color, best_weight = max(bucket.items(), key=lambda kv: kv[1])
            total = sum(bucket.values())
            if best_weight >= min_weight and best_weight / max(total, 1e-6) >= 0.48:
                result[number] = best_color
        return result

    def resolved_colors(self) -> dict[int, str]:
        """Combine front, angle, and rear votes with front/rear priority."""
        result = {}
        for number in range(1, 5):
            combined = defaultdict(float)
            for view, factor in (("front", 1.3), ("rear", 1.2), ("angle", 0.8)):
                for color, weight in self.votes[view][number].items():
                    combined[color] += weight * factor
            if combined:
                result[number] = max(combined.items(), key=lambda kv: kv[1])[0]
        return result


def z_rotation(yaw: float) -> np.ndarray:
    c, s = cos(yaw), sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)


def plate_candidates(hsv: np.ndarray, min_area: float = 40.0):
    """Find candidate quadrilateral contours matching the bright blue plate."""
    blue = cv2.inRange(hsv, (98, 110, 45), (135, 255, 255))
    blue = cv2.morphologyEx(blue, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    contours, _ = cv2.findContours(blue, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for contour in sorted(contours, key=cv2.contourArea, reverse=True)[:8]:
        area = cv2.contourArea(contour)
        if area < min_area:
            break
        corners = cv2.approxPolyDP(contour, 0.03 * cv2.arcLength(contour, True), True)
        if len(corners) != 4 or not cv2.isContourConvex(corners):
            continue
        points = corners[:, 0].astype(np.float64)
        delta = points - points.mean(axis=0)
        points = points[np.argsort(np.arctan2(delta[:, 1], delta[:, 0]))]
        if min(np.linalg.norm(points - np.roll(points, 1, axis=0), axis=1)) >= 5.0:
            yield points


def find_towers(
    hsv: np.ndarray,
    intrinsics: np.ndarray,
    distortion: np.ndarray,
    camera_rotation: np.ndarray,
    camera_position: np.ndarray,
    max_distance: float = 8.5,
) -> list[PlateDetection]:
    """Detect all visible blue plates and solve 3D tower poses in aruco_map."""
    detections: list[PlateDetection] = []
    for polygon in plate_candidates(hsv):
        best_for_poly: PlateDetection | None = None
        for start in range(4):
            points = np.ascontiguousarray(np.roll(polygon, -start, axis=0))
            count, rotations, translations, errors = cv2.solvePnPGeneric(
                PLATE_CORNERS, points, intrinsics, distortion, flags=cv2.SOLVEPNP_ITERATIVE
            )
            if not count:
                continue
            for rot_vec, trans_vec, error in zip(rotations, translations, errors):
                translation = trans_vec.ravel()
                reproj = float(error[0])
                if (
                    translation[2] <= 0.4 or not np.all(np.isfinite(translation))
                    or not np.all(np.isfinite(rot_vec)) or not np.isfinite(reproj)
                ):
                    continue
                distance = float(np.linalg.norm(translation))
                if distance > max_distance:
                    continue
                orientation = camera_rotation @ cv2.Rodrigues(rot_vec)[0]
                up = orientation[:, 1]
                normal = orientation[:, 2]
                plate = camera_position + camera_rotation @ translation
                height_error = abs(float(plate[2]) - PLATE_HEIGHT)
                if up[2] < 0.80 or height_error > 0.35:
                    continue
                if float(normal @ (camera_position - plate)) <= 0.0:
                    continue
                horiz_norm = hypot(float(normal[0]), float(normal[1]))
                if horiz_norm < 1e-4:
                    continue
                horizontal = normal[:2] / horiz_norm
                if reproj > 3.0 or distance > 7.8:
                    continue
                score = reproj + 6.0 * abs(float(normal[2])) + 9.0 * height_error
                if best_for_poly is None or score < best_for_poly.score:
                    center = plate[:2] - PLATE_OFFSET * horizontal
                    yaw = atan2(float(horizontal[0]), float(-horizontal[1]))
                    best_for_poly = PlateDetection(
                        pose=TowerPose(float(center[0]), float(center[1]), yaw),
                        plate_world=plate,
                        distance=distance,
                        reprojection_px=reproj,
                        corners=points,
                        score=score,
                        rotation_cam=rot_vec,
                        translation_cam=translation,
                    )
        if best_for_poly is not None:
            detections.append(best_for_poly)
    return detections


def detect_color(
    hsv: np.ndarray,
    center: np.ndarray,
    width: float,
    height: float,
    tower_id: str,
    number: int,
) -> ColorGate | None:
    """Classify insulator ceramic color within a projected bounding gate."""
    x, y = float(center[0]), float(center[1])
    rx, ry = max(6.0, width * 0.80), max(7.0, height * 0.73)
    left = max(0, int(np.floor(x - rx)))
    right = min(hsv.shape[1], int(np.ceil(x + rx)) + 1)
    top = max(0, int(np.floor(y - ry)))
    bottom = min(hsv.shape[0], int(np.ceil(y + ry)) + 1)
    if right - left < 4 or bottom - top < 4:
        return None

    hue, saturation, value = cv2.split(hsv[top:bottom, left:right])
    red = ((hue <= 4) | (hue >= 170)) & (saturation >= 115) & (value >= 55)
    brown = (hue >= 5) & (hue <= 28) & (saturation >= 75) & (value >= 25) & ~red
    black = (value <= 85) & (saturation <= 115)

    grid_y, grid_x = np.ogrid[top:bottom, left:right]
    weights = np.exp(-0.6 * (((grid_x - x) / rx) ** 2 + ((grid_y - y) / ry) ** 2))
    masks = {"red": red, "brown": brown, "black": black}
    scores = {color: float(weights[mask].sum()) for color, mask in masks.items()}
    threshold = max(4.5, width * height * 0.08)
    accepted = {color: score for color, score in scores.items() if score >= threshold}
    chromatic = [color for color in accepted if color != "black"]
    color = max(chromatic, key=scores.get) if chromatic else next(iter(accepted), None)
    return ColorGate(tower_id, number, (left, top, right, bottom), scores, threshold, color)


class MultiTowerTracker:
    """Cluster plate detections across multiple towers and classify insulators."""

    def __init__(
        self,
        cluster_radius_m: float = 1.15,
        confirm_samples: int = 3,
        max_insulator_distance: float = 3.5,
        require_inspect_gate: bool = False,
        max_towers: int = 3,
    ):
        self.cluster_radius_m = cluster_radius_m
        self.confirm_samples = confirm_samples
        self.max_insulator_distance = max_insulator_distance
        self.require_inspect_gate = require_inspect_gate
        self.max_towers = max_towers
        self.active_target: str | None = None
        self._tracks: list[TowerTrack] = []
        self._next_track_idx = 1
        self._next_tower_num = 1
        self.last_detections: list[PlateDetection] = []
        self.last_gates: list[ColorGate] = []
        self.last_view_labels: dict[str, tuple[str, float]] = {}

    def set_inspect_target(self, tower_id: str | None):
        self.active_target = tower_id if tower_id else None

    def reset(self):
        self.active_target = None
        self._tracks.clear()
        self._next_track_idx = 1
        self._next_tower_num = 1
        self.last_detections = []
        self.last_gates = []
        self.last_view_labels = {}

    @property
    def confirmed_tracks(self) -> list[TowerTrack]:
        return [t for t in self._tracks if t.tower_id is not None]

    def _match_track(self, pose: TowerPose) -> TowerTrack | None:
        best_track = None
        best_dist = self.cluster_radius_m
        for track in self._tracks:
            est = track.estimate_pose()
            if est is None:
                continue
            d = hypot(pose.x - est.x, pose.y - est.y)
            if d < best_dist:
                best_dist = d
                best_track = track
        return best_track

    def _merge_close_tracks(self):
        """Merge duplicate provisional/confirmed tracks if their medians converge."""
        i = 0
        while i < len(self._tracks):
            pi = self._tracks[i].estimate_pose()
            if pi is None:
                i += 1
                continue
            j = i + 1
            while j < len(self._tracks):
                pj = self._tracks[j].estimate_pose()
                if pj is not None and hypot(pi.x - pj.x, pi.y - pj.y) < 0.75:
                    keep, drop = (self._tracks[i], self._tracks[j])
                    if keep.tower_id is None and drop.tower_id is not None:
                        keep, drop = drop, keep
                    keep.samples.extend(drop.samples)
                    for view in ("front", "angle", "rear"):
                        for num in range(1, 5):
                            for c, w in drop.votes[view][num].items():
                                keep.votes[view][num][c] += w
                    keep.front_frames += drop.front_frames
                    keep.rear_frames += drop.rear_frames
                    self._tracks.remove(drop)
                    continue
                j += 1
            i += 1

    def observe(
        self,
        bgr: np.ndarray,
        intrinsics: np.ndarray,
        distortion: np.ndarray,
        camera_rotation: np.ndarray,
        camera_position: np.ndarray,
    ) -> list[str]:
        """Process one synchronized frame and return newly confirmed tower IDs."""
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        detections = find_towers(hsv, intrinsics, distortion, camera_rotation, camera_position)
        self.last_detections = detections
        newly_confirmed: list[str] = []

        for det in detections:
            track = self._match_track(det.pose)
            if track is None:
                # Never create more than max_towers confirmed tracks; refine nearest instead.
                if len(self.confirmed_tracks) >= self.max_towers:
                    nearest = min(
                        self.confirmed_tracks,
                        key=lambda t: hypot(det.pose.x - t.estimate_pose().x, det.pose.y - t.estimate_pose().y),
                    )
                    est = nearest.estimate_pose()
                    if est is not None and hypot(det.pose.x - est.x, det.pose.y - est.y) <= 2.2:
                        track = nearest
                    else:
                        continue
                else:
                    track = TowerTrack(track_idx=self._next_track_idx)
                    self._next_track_idx += 1
                    self._tracks.append(track)
            track.samples.append((det.pose, det.distance))
            if len(track.samples) > 120:
                # Keep closer observations prioritized when trimming history.
                track.samples.sort(key=lambda item: item[1])
                del track.samples[100:]
            if track.tower_id is None and len(track.samples) >= self.confirm_samples:
                if len(self.confirmed_tracks) >= self.max_towers:
                    continue
                track.tower_id = f"tower_{self._next_tower_num:02d}"
                self._next_tower_num += 1
                newly_confirmed.append(track.tower_id)

        if len(self._tracks) > 1:
            self._merge_close_tracks()

        plates_by_track: dict[int, PlateDetection] = {}
        for det in sorted(detections, key=lambda item: item.score):
            track = self._match_track(det.pose)
            if track is not None:
                plates_by_track.setdefault(track.track_idx, det)

        # Score insulators on confirmed towers sorted nearest-first.
        gates: list[ColorGate] = []
        view_labels: dict[str, tuple[str, float]] = {}
        confirmed_with_dist = []
        for track in self.confirmed_tracks:
            plate = plates_by_track.get(track.track_idx)
            pose = plate.pose if plate is not None else track.estimate_pose()
            if pose is None:
                continue
            dist_xy = hypot(float(camera_position[0]) - pose.x, float(camera_position[1]) - pose.y)
            confirmed_with_dist.append((dist_xy, track, pose, plate))
        confirmed_with_dist.sort(key=lambda item: item[0])

        for dist_xy, track, pose, plate in confirmed_with_dist:
            if self.require_inspect_gate and track.tower_id != self.active_target:
                continue
            if dist_xy < 0.55 or dist_xy > self.max_insulator_distance:
                continue
            direction = np.array([float(camera_position[0]) - pose.x, float(camera_position[1]) - pose.y])
            facing = float(direction @ pose.front_normal) / max(dist_xy, 1e-6)
            if facing >= 0.42:
                view_kind = "front"
            elif facing <= -0.45:
                view_kind = "rear"
            elif abs(facing) >= 0.10:
                view_kind = "angle"
            else:
                continue
            view_labels[track.tower_id] = (view_kind, dist_xy)

            if plate is not None:
                points = INSULATORS_FROM_PLATE
                rvec, origin = plate.rotation_cam, plate.translation_cam
                rotation = cv2.Rodrigues(rvec)[0]
            elif view_kind == "rear":
                points = INSULATORS
                rotation = camera_rotation.T @ z_rotation(pose.yaw)
                rvec = cv2.Rodrigues(rotation)[0]
                center = np.array([pose.x, pose.y, 0.0], dtype=np.float64)
                origin = camera_rotation.T @ (center - camera_position)
            else:
                # Without the plate, an old map pose can put the front gates on the lattice.
                continue
            centers_cam = points @ rotation.T + origin
            if np.any(centers_cam[:, 2] <= 0.4):
                continue

            pixels, _ = cv2.projectPoints(points, rvec, origin, intrinsics, distortion)
            weight = 1.0 / max(1.0, dist_xy ** 4)
            scored_any = False
            for number, (pixel, cam_pt) in enumerate(zip(pixels[:, 0], centers_cam), 1):
                w_px = 0.10 * intrinsics[0, 0] / cam_pt[2]
                h_px = 0.13 * intrinsics[1, 1] / cam_pt[2]
                gate = detect_color(hsv, pixel, w_px, h_px, track.tower_id, number)
                if gate is not None:
                    gates.append(gate)
                    if gate.color is not None:
                        track.votes[view_kind][number][gate.color] += weight
                        scored_any = True
            if scored_any:
                if view_kind == "front":
                    track.front_frames += 1
                elif view_kind == "rear":
                    track.rear_frames += 1

        self.last_gates = gates
        self.last_view_labels = view_labels
        return newly_confirmed

    def build_insulators_payload(self) -> dict:
        """Build the /insulators JSON payload."""
        records = []
        towers_summary = []
        for track in sorted(self.confirmed_tracks, key=lambda t: t.tower_id or ""):
            pose = track.estimate_pose()
            if pose is None or track.tower_id is None:
                continue
            x = round(pose.x, 4)
            y = round(pose.y, 4)
            resolved = track.resolved_colors()
            front_colors = track.view_colors("front")
            rear_colors = track.view_colors("rear")
            for number in sorted(resolved):
                color = resolved[number]
                records.append({
                    "tower_id": track.tower_id,
                    "number": number,
                    "x": x,
                    "y": y,
                    "color": color,
                    "state": STATES[color],
                })
            towers_summary.append({
                "tower_id": track.tower_id,
                "x": x,
                "y": y,
                "yaw": round(pose.yaw, 4),
                "front_normal": [round(float(pose.front_normal[0]), 4), round(float(pose.front_normal[1]), 4)],
                "samples": len(track.samples),
                "front_confirmed": len(front_colors) == 4 and track.front_frames >= 3,
                "rear_confirmed": len(rear_colors) == 4 and track.rear_frames >= 3,
                "insulators_count": len(resolved),
            })
        return {
            "frame_id": "aruco_map",
            "insulators": records,
            "towers": towers_summary,
        }

    def build_towers_payload(self) -> dict:
        """Build the /nto/towers_detected JSON payload for mission planning."""
        payload = self.build_insulators_payload()
        return {
            "frame_id": "aruco_map",
            "towers": payload["towers"],
            "provisional_count": sum(1 for t in self._tracks if t.tower_id is None),
        }

    def render_debug_image(
        self,
        bgr: np.ndarray,
        intrinsics: np.ndarray,
        distortion: np.ndarray,
        camera_rotation: np.ndarray,
        camera_position: np.ndarray,
        sync_delta_ms: float | None = None,
    ) -> np.ndarray:
        """Render annotated front camera image with detected plates and insulators."""
        canvas = bgr.copy()
        h, w = canvas.shape[:2]

        # Draw blue plate detections.
        for det in self.last_detections:
            pts = det.corners.astype(np.int32).reshape(-1, 1, 2)
            cv2.polylines(canvas, [pts], True, (255, 230, 0), 2, cv2.LINE_AA)
            label = f"plate {det.distance:.1f}m err={det.reprojection_px:.1f}px"
            anchor = tuple(pts[0, 0])
            cv2.putText(
                canvas, label, (max(4, anchor[0] - 20), max(16, anchor[1] - 8)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 240, 80), 1, cv2.LINE_AA,
            )

        # Draw projected base centers and tower IDs.
        for track in self.confirmed_tracks:
            pose = track.estimate_pose()
            if pose is None or track.tower_id is None:
                continue
            base_cam = camera_rotation.T @ (np.array([pose.x, pose.y, 0.60]) - camera_position)
            if base_cam[2] <= 0.4:
                continue
            pt, _ = cv2.projectPoints(
                np.array([[0.0, 0.0, 0.60]], dtype=np.float64),
                cv2.Rodrigues(camera_rotation.T @ z_rotation(pose.yaw))[0],
                camera_rotation.T @ (np.array([pose.x, pose.y, 0.0]) - camera_position),
                intrinsics, distortion,
            )
            px, py = int(pt[0, 0, 0]), int(pt[0, 0, 1])
            if 0 <= px < w and 0 <= py < h:
                view_info = self.last_view_labels.get(track.tower_id)
                view_str = f" [{view_info[0].upper()} {view_info[1]:.1f}m]" if view_info else ""
                cv2.circle(canvas, (px, py), 5, (0, 255, 180), -1)
                txt = f"{track.tower_id} ({pose.x:.2f},{pose.y:.2f}){view_str}"
                tx = max(6, min(w - 220, px - 65))
                ty = max(44, min(h - 10, py + 22))
                cv2.rectangle(canvas, (tx - 3, ty - 13), (tx + len(txt) * 7 + 4, ty + 4), (15, 12, 18), -1)
                cv2.putText(
                    canvas, txt, (tx, ty),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.40, (0, 255, 180), 1, cv2.LINE_AA,
                )

        # Draw projected insulator color gates.
        for gate in self.last_gates:
            l, t, r, b = gate.bounds
            col = DRAW_COLORS_BGR[gate.color]
            cv2.rectangle(canvas, (l, t), (r, b), col, 2)
            state_txt = gate.color if gate.color else "?"
            cv2.putText(
                canvas, f"#{gate.number}:{state_txt}",
                (l, max(14, t - 4)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1, cv2.LINE_AA,
            )

        # Top HUD status bar.
        ins_count = sum(len(t.resolved_colors()) for t in self.confirmed_tracks)
        sync_txt = f" | sync {sync_delta_ms:.0f}ms" if sync_delta_ms is not None else ""
        hud = f"Towers: {len(self.confirmed_tracks)} | Insulators: {ins_count}{sync_txt}"
        cv2.rectangle(canvas, (0, 0), (w, 26), (20, 14, 18), -1)
        cv2.putText(canvas, hud, (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (120, 230, 255), 1, cv2.LINE_AA)
        return canvas
