"""Single-tower inspection from calibrated BGR images and camera poses."""

from collections import Counter, deque
from dataclasses import dataclass, field
from math import atan2, cos, hypot, pi, sin

import cv2
import numpy as np


PLATE_HALF = 0.10
PLATE_HEIGHT = 0.60
PLATE_OFFSET = 0.24215
PLATE_CORNERS = np.array([
    [-PLATE_HALF, PLATE_HALF, 0], [PLATE_HALF, PLATE_HALF, 0],
    [PLATE_HALF, -PLATE_HALF, 0], [-PLATE_HALF, -PLATE_HALF, 0],
], dtype=np.float64)
# The center and envelope of each colored ceramic, in tower coordinates.
INSULATORS = np.array([
    [0.60, 0, 1.068], [-0.60, 0, 1.068],
    [-0.60, 0, 0.768], [0.60, 0, 0.768],
], dtype=np.float64)
STATES = {"black": "Исправен", "brown": "Износ", "red": "Дефект"}
SCAN_VIEWS = ("front", "angle", "rear")
TOWER_ID = "tower_01"
MIN_OBSERVATIONS = 4


@dataclass(frozen=True)
class TowerPose:
    x: float
    y: float
    yaw: float


@dataclass
class ColorGate:
    number: int
    bounds: tuple
    masks: dict
    scores: dict
    threshold: float
    color: str | None


@dataclass
class VisionTrace:
    blue: np.ndarray | None = None
    candidates: list = field(default_factory=list)
    corners: np.ndarray | None = None
    reprojection_px: float | None = None
    sample: TowerPose | None = None
    facing: float | None = None
    gates: list = field(default_factory=list)
    status: str = ""


def z_rotation(yaw):
    return np.array([[cos(yaw), -sin(yaw), 0], [sin(yaw), cos(yaw), 0], [0, 0, 1]])


def plate_candidates(hsv, trace=None):
    blue = cv2.inRange(hsv, (99, 120, 50), (133, 255, 255))
    blue = cv2.morphologyEx(blue, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    if trace is not None:
        trace.blue = blue
    contours, _ = cv2.findContours(blue, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for contour in sorted(contours, key=cv2.contourArea, reverse=True)[:4]:
        area = cv2.contourArea(contour)
        if area < 90:
            break
        corners = cv2.approxPolyDP(contour, 0.026 * cv2.arcLength(contour, True), True)
        if len(corners) != 4 or not cv2.isContourConvex(corners):
            continue
        points = corners[:, 0].astype(np.float64)
        delta = points - points.mean(axis=0)
        points = points[np.argsort(np.arctan2(delta[:, 1], delta[:, 0]))]
        if min(np.linalg.norm(points - np.roll(points, 1, axis=0), axis=1)) >= 8:
            yield points


def find_tower(hsv, intrinsics, distortion, camera_rotation, camera_position, trace=None):
    best = None
    best_score = float("inf")
    for polygon in plate_candidates(hsv, trace):
        if trace is not None:
            trace.candidates.append(polygon)
        for start in range(4):
            points = np.ascontiguousarray(np.roll(polygon, -start, axis=0))
            count, rotations, translations, errors = cv2.solvePnPGeneric(
                PLATE_CORNERS, points, intrinsics, distortion, flags=cv2.SOLVEPNP_IPPE_SQUARE
            )
            if not count:
                continue
            for rotation, translation, error in zip(rotations, translations, errors):
                translation = translation.ravel()
                if translation[2] <= 0 or not np.all(np.isfinite(translation)):
                    continue
                orientation = camera_rotation @ cv2.Rodrigues(rotation)[0]
                up = orientation[:, 1]
                normal = orientation[:, 2]
                plate = camera_position + camera_rotation @ translation
                height_error = abs(plate[2] - PLATE_HEIGHT)
                if up[2] < 0.84 or height_error > 0.30 or normal @ (camera_position - plate) <= 0:
                    continue
                # Upright geometry and known plate height resolve the planar ambiguity.
                horizontal = normal[:2] / hypot(*normal[:2])
                score = float(error[0]) + 6 * abs(normal[2]) + 9 * height_error
                if score < best_score:
                    center = plate[:2] - PLATE_OFFSET * horizontal
                    best = TowerPose(*map(float, center), atan2(horizontal[0], -horizontal[1]))
                    best_score = score
                    if trace is not None:
                        trace.corners = points
                        trace.reprojection_px = float(error[0])
                        trace.sample = best
    return best


def dominant(votes):
    if not votes:
        return None
    color, count = votes.most_common(1)[0]
    if count >= MIN_OBSERVATIONS and count / votes.total() >= 0.60:
        return color
    return None


def detect_color(hsv, center, width, height, trace=None, number=0):
    """Find a colored ceramic within an image gate around its projected center."""
    x, y = center
    rx, ry = max(6, width * 0.80), max(7, height * 0.73)
    left, right = int(np.floor(x - rx)), int(np.ceil(x + rx)) + 1
    top, bottom = int(np.floor(y - ry)), int(np.ceil(y + ry)) + 1
    if left < 0 or top < 0 or right > hsv.shape[1] or bottom > hsv.shape[0]:
        return None
    hue, saturation, value = cv2.split(hsv[top:bottom, left:right])
    red = ((hue <= 8) | (hue >= 169)) & (saturation >= 108) & (value >= 45)
    brown = (hue >= 8) & (hue <= 32) & (saturation >= 75) & (value >= 38) & ~red
    black = (value <= 82) & (saturation <= 115)
    grid_y, grid_x = np.ogrid[top:bottom, left:right]
    weights = np.exp(-0.6 * (((grid_x - x) / rx) ** 2 + ((grid_y - y) / ry) ** 2))
    masks = {"red": red, "brown": brown, "black": black}
    scores = {color: float(weights[mask].sum()) for color, mask in masks.items()}
    threshold = max(5, width * height * 0.08)
    accepted = {color: score for color, score in scores.items() if score >= threshold}
    # Chromatic pixels identify the ceramic even with dark steel behind it.
    chromatic = [color for color in accepted if color != "black"]
    color = max(chromatic, key=scores.get) if chromatic else next(iter(accepted), None)
    if trace is not None:
        trace.gates.append(ColorGate(number, (left, top, right, bottom), masks, scores, threshold, color))
    return color


class TowerInspector:
    def __init__(self):
        self.poses = deque(maxlen=80)
        self.votes = {
            view: {number: Counter() for number in range(1, 5)} for view in SCAN_VIEWS
        }
        self.records = {}

    @property
    def pose(self):
        if len(self.poses) < MIN_OBSERVATIONS:
            return None
        poses = np.array([(p.x, p.y, p.yaw) for p in self.poses])
        center = np.median(poses[:, :2], axis=0)
        good = poses[np.linalg.norm(poses[:, :2] - center, axis=1) <= 0.30]
        if len(good) < MIN_OBSERVATIONS:
            return None
        yaw = atan2(np.sin(good[:, 2]).sum(), np.cos(good[:, 2]).sum())
        return TowerPose(*map(float, np.median(good[:, :2], axis=0)), yaw)

    def colors(self, view):
        return {number: color for number, votes in self.votes[view].items()
                if (color := dominant(votes)) is not None}

    def observe(self, view, bgr, intrinsics, distortion, camera_rotation, camera_position, trace=None):
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        if view != "rear":
            observed = find_tower(hsv, intrinsics, distortion, camera_rotation, camera_position, trace)
            if observed is not None:
                self.poses.append(observed)
        pose = self.pose
        if pose is None:
            if trace is not None:
                trace.status = "Accumulating plate poses" if self.poses else "No valid blue plate pose"
            return

        rotation = z_rotation(pose.yaw)
        center = np.array([pose.x, pose.y, 0])
        direction = camera_position[:2] - center[:2]
        if np.linalg.norm(direction) < 0.5:
            if trace is not None:
                trace.status = "Camera too close to tower center"
            return
        facing = float(direction @ -rotation[:2, 1] / np.linalg.norm(direction))
        if trace is not None:
            trace.facing = facing
        if (view == "rear" and facing > -0.50) or (view != "rear" and facing < 0.45):
            if trace is not None:
                trace.status = "View rejected by pose geometry"
            return

        tower_to_camera = camera_rotation.T @ rotation
        origin = camera_rotation.T @ (center - camera_position)
        centers_camera = INSULATORS @ tower_to_camera.T + origin
        if np.any(centers_camera[:, 2] <= 0):
            if trace is not None:
                trace.status = "Insulator projection behind camera"
            return
        pixels, _ = cv2.projectPoints(
            INSULATORS, cv2.Rodrigues(tower_to_camera)[0], origin, intrinsics, distortion
        )
        for number, (pixel, camera_center) in enumerate(zip(pixels[:, 0], centers_camera), 1):
            width = 0.10 * intrinsics[0, 0] / camera_center[2]
            height = 0.13 * intrinsics[1, 1] / camera_center[2]
            color = detect_color(hsv, pixel, width, height, trace, number)
            if color:
                self.votes[view][number][color] += 1
        self.update_records(pose)
        if trace is not None:
            trace.status = "Scoring projected insulators"

    def update_records(self, pose):
        front = self.colors("front")
        angle = self.colors("angle")
        rear = self.colors("rear")
        for number in range(1, 5):
            votes = Counter(color for color in (front.get(number), angle.get(number), rear.get(number)) if color)
            if not votes:
                continue
            color = votes.most_common(1)[0][0]
            self.records[(TOWER_ID, number)] = {
                "tower_id": TOWER_ID, "number": number, "color": color, "state": STATES[color],
                "x": round(pose.x, 4), "y": round(pose.y, 4),
            }

    def report(self):
        views = {view: self.colors(view) for view in SCAN_VIEWS}
        front, rear = views["front"], views["rear"]
        return {
            "frame_id": "aruco_map",
            "insulators": [self.records[key] for key in sorted(self.records)],
            "views": views,
            "rear_confirmed": len(front) == 4 and rear == front,
        }
