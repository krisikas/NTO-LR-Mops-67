"""Waypoint and search planning helpers for autonomous 3-tower inspection."""

from dataclasses import dataclass
from math import atan2, dist, hypot, inf, pi


FIELD_MIN = 0.60
FIELD_MAX = 12.80
ARUCO_BOX_MIN = 0.0
ARUCO_BOX_MAX = 13.6


@dataclass(frozen=True)
class Waypoint:
    x: float
    y: float
    z: float
    yaw: float
    label: str = ""


def clamp(value: float, low: float = FIELD_MIN, high: float = FIELD_MAX) -> float:
    return max(low, min(high, value))


def clamp_xy(x: float, y: float, low: float = FIELD_MIN, high: float = FIELD_MAX) -> tuple[float, float]:
    return clamp(x, low, high), clamp(y, low, high)


def yaw_to_target(from_xy: tuple[float, float], to_xy: tuple[float, float]) -> float:
    return atan2(to_xy[1] - from_xy[1], to_xy[0] - from_xy[0])


def build_outer_square_waypoints(z_scan: float = 1.25, lo: float = 0.65, hi: float = 12.75) -> list[Waypoint]:
    """Fly a wide outer square outside the tower zone [2.5, 10.8] looking inward."""
    return [
        Waypoint(lo, lo, z_scan, 0.0, "старт"),
        Waypoint(lo, hi, z_scan, 0.0, "верхний левый угол"),
        Waypoint(hi, hi, z_scan, -pi / 2, "верхний правый угол"),
        Waypoint(hi, lo, z_scan, pi, "нижний правый угол"),
        Waypoint(lo, lo, z_scan, pi / 2, "замыкание квадрата"),
    ]


def ray_distance_to_boundary(
    x: float,
    y: float,
    nx: float,
    ny: float,
    min_b: float = ARUCO_BOX_MIN,
    max_b: float = ARUCO_BOX_MAX,
) -> float:
    """Distance from (x, y) along ray (nx, ny) to the field boundary [min_b, max_b]^2."""
    norm = hypot(nx, ny)
    if norm < 1e-6:
        return inf
    dx, dy = nx / norm, ny / norm

    tx = inf
    if dx > 1e-6:
        tx = (max_b - x) / dx
    elif dx < -1e-6:
        tx = (min_b - x) / dx

    ty = inf
    if dy > 1e-6:
        ty = (max_b - y) / dy
    elif dy < -1e-6:
        ty = (min_b - y) / dy

    return max(0.0, min(tx, ty))


def pick_boundary_lead_tower(towers: list[dict]) -> tuple[dict, float]:
    """Select the detected tower whose blue-plate normal ray hits the boundary first."""
    if not towers:
        raise ValueError("Cannot pick lead tower from empty list")

    def score(tower: dict) -> float:
        fn = tower.get("front_normal", [1.0, 0.0])
        return ray_distance_to_boundary(
            float(tower["x"]), float(tower["y"]), float(fn[0]), float(fn[1])
        )

    best = min(towers, key=score)
    return best, score(best)


def build_next_tower_search_waypoints(
    anchor_xy: tuple[float, float],
    front_normal: tuple[float, float],
    inspected_towers: list[dict],
    z_scan: float = 1.70,
) -> list[Waypoint]:
    """Search along the line axis from anchor tower (with +-1.5 m offset) for next tower."""
    nx, ny = front_normal
    norm = hypot(nx, ny)
    if norm < 1e-6:
        ux, uy = 1.0, 0.0
    else:
        ux, uy = nx / norm, ny / norm
    lx, ly = -uy, ux

    look_yaw = atan2(-uy, -ux)
    candidates: list[tuple[float, float, str]] = []
    # Since we start at the lead tower whose blue plate faces the boundary,
    # remaining towers typically lie behind it (-u), so check -u first, then +u.
    for s in (-2.6, 3.6, -5.8, 6.8, -8.5, 9.0):
        for side_tag, side in (("L", 1.5), ("R", -1.5)):
            wx, wy = clamp_xy(
                anchor_xy[0] + s * ux + side * lx,
                anchor_xy[1] + s * uy + side * ly,
                low=1.4,
                high=11.8,
            )
            if any(dist((wx, wy), (t["x"], t["y"])) < 1.6 for t in inspected_towers):
                continue
            candidates.append((wx, wy, f"next_{s:+.1f}_{side_tag}"))

    unique: list[tuple[float, float, str]] = []
    for wx, wy, tag in candidates:
        if all(dist((wx, wy), (ux0, uy0)) > 0.9 for ux0, uy0, _ in unique):
            unique.append((wx, wy, tag))

    waypoints: list[Waypoint] = []
    for wx, wy, tag in unique:
        waypoints.append(Waypoint(wx, wy, z_scan, look_yaw, f"{tag}_c"))
        waypoints.append(Waypoint(wx, wy, z_scan, look_yaw + 0.40, f"{tag}_l"))
        waypoints.append(Waypoint(wx, wy, z_scan, look_yaw - 0.40, f"{tag}_r"))
    return waypoints


def order_towers_along_line(towers: list[dict], start_xy: tuple[float, float]) -> list[dict]:
    """Order discovered towers along the line, starting from nearest to start_xy."""
    if len(towers) <= 1:
        return list(towers)
    remaining = list(towers)
    ordered = []
    cur = start_xy
    while remaining:
        nxt = min(remaining, key=lambda t: dist(cur, (t["x"], t["y"])))
        ordered.append(nxt)
        cur = (nxt["x"], nxt["y"])
        remaining.remove(nxt)
    return ordered


def build_tower_inspection_points(
    tower: dict,
    standoff_m: float = 1.95,
    z_inspect: float = 1.15,
    *,
    avoid_xy: tuple[float, float] | None = None,
) -> tuple[Waypoint, Waypoint]:
    """Compute front and rear inspection waypoints facing the tower center."""
    tx, ty = float(tower["x"]), float(tower["y"])
    fn = tower.get("front_normal", [1.0, 0.0])
    nx, ny = float(fn[0]), float(fn[1])
    norm = hypot(nx, ny)
    if norm < 1e-6:
        nx, ny = 1.0, 0.0
    else:
        nx, ny = nx / norm, ny / norm

    fx, fy = clamp_xy(tx + standoff_m * nx, ty + standoff_m * ny)
    rx, ry = clamp_xy(tx - standoff_m * nx, ty - standoff_m * ny)

    if avoid_xy is not None and dist((fx, fy), avoid_xy) < 1.0:
        # Keep the camera at the same range but shift its view around the previous tower.
        front_options = (
            clamp_xy(
                tx + standoff_m * (0.8 * nx - side * 0.6 * ny),
                ty + standoff_m * (0.8 * ny + side * 0.6 * nx),
            )
            for side in (1, -1)
        )
        fx, fy = max(front_options, key=lambda point: min(1.0, dist(point, avoid_xy)))

    front_wp = Waypoint(fx, fy, z_inspect, yaw_to_target((fx, fy), (tx, ty)), "front")
    rear_wp = Waypoint(rx, ry, z_inspect, yaw_to_target((rx, ry), (tx, ty)), "rear")
    return front_wp, rear_wp


def build_tower_side_pass(
    from_xy: tuple[float, float],
    to_xy: tuple[float, float],
    tower: dict,
    clearance: float = 1.5,
) -> tuple[tuple[float, float], tuple[float, float]]:
    """Make two waypoints on the same side of the previous tower."""
    tx, ty = tower["x"], tower["y"]
    nx, ny = tower["front_normal"]
    length = hypot(nx, ny)
    if length <= 1e-6:
        return from_xy, to_xy
    sx, sy = -ny / length, nx / length

    def lateral(point):
        return (point[0] - tx) * sx + (point[1] - ty) * sy

    def shift(point, offset):
        delta = offset - lateral(point)
        return clamp_xy(point[0] + delta * sx, point[1] + delta * sy)

    def segment_clearance(start, end):
        dx, dy = end[0] - start[0], end[1] - start[1]
        length_sq = dx * dx + dy * dy
        if length_sq <= 1e-8:
            return dist(start, (tx, ty))
        along = clamp(((tx - start[0]) * dx + (ty - start[1]) * dy) / length_sq, 0.0, 1.0)
        return dist((start[0] + along * dx, start[1] + along * dy), (tx, ty))

    def side_route(side):
        entry = shift(from_xy, side * clearance)
        exit_point = shift(to_xy, side * clearance)
        available = min(
            segment_clearance(from_xy, entry),
            segment_clearance(entry, exit_point),
            segment_clearance(exit_point, to_xy),
        )
        route_length = dist(from_xy, entry) + dist(entry, exit_point) + dist(exit_point, to_xy)
        return -min(clearance, available), route_length, (entry, exit_point)

    return min(side_route(-1), side_route(1), key=lambda option: option[:2])[2]


def _square_perimeter_param(x: float, y: float, lo: float, hi: float) -> float:
    """Map a point near the outer square perimeter to arclength in [0, 4 * (hi - lo))."""
    span = hi - lo
    candidates = [
        (abs(x - lo), clamp(y, lo, hi) - lo),
        (abs(y - hi), span + (clamp(x, lo, hi) - lo)),
        (abs(x - hi), 2.0 * span + (hi - clamp(y, lo, hi))),
        (abs(y - lo), 3.0 * span + (hi - clamp(x, lo, hi))),
    ]
    return min(candidates, key=lambda item: item[0])[1]


def _square_point_from_param(s: float, lo: float, hi: float) -> tuple[float, float]:
    span = hi - lo
    s_mod = s % (4.0 * span)
    if s_mod < span:
        return (lo, lo + s_mod)
    if s_mod < 2.0 * span:
        return (lo + (s_mod - span), hi)
    if s_mod < 3.0 * span:
        return (hi, hi - (s_mod - 2.0 * span))
    return (hi - (s_mod - 3.0 * span), lo)


def build_perimeter_approach_waypoints(
    from_xy: tuple[float, float],
    to_xy: tuple[float, float],
    z_safe: float,
    lo: float = 0.65,
    hi: float = 12.75,
) -> list[Waypoint]:
    """Follow the outer corridor to the point where the approach should begin."""
    if dist(from_xy, to_xy) <= 2.6:
        return []

    edge_candidates = [
        (lo, clamp(to_xy[1], lo, hi)),
        (clamp(to_xy[0], lo, hi), hi),
        (hi, clamp(to_xy[1], lo, hi)),
        (clamp(to_xy[0], lo, hi), lo),
    ]
    entry_xy = min(edge_candidates, key=lambda pt: dist(pt, to_xy))

    span = hi - lo
    total = 4.0 * span
    s_start = _square_perimeter_param(from_xy[0], from_xy[1], lo, hi)
    s_end = _square_perimeter_param(entry_xy[0], entry_xy[1], lo, hi)
    ds_cw = (s_end - s_start) % total
    ds_ccw = (s_start - s_end) % total

    points_xy: list[tuple[float, float]] = []
    if ds_cw <= ds_ccw:
        for k in range(1, 5):
            corner_s = (int(s_start // span) + k) * span
            step = corner_s - s_start
            if 0.25 < step < ds_cw - 0.25:
                points_xy.append(_square_point_from_param(corner_s, lo, hi))
    else:
        for k in range(0, 4):
            corner_s = (int(s_start // span) - k) * span
            step = (s_start - corner_s) % total
            if 0.25 < step < ds_ccw - 0.25:
                points_xy.append(_square_point_from_param(corner_s, lo, hi))

    if not points_xy or dist(points_xy[-1], entry_xy) > 0.25:
        if dist(from_xy, entry_xy) > 0.25:
            points_xy.append(entry_xy)
    waypoints: list[Waypoint] = []
    prev = from_xy
    for idx, pt in enumerate(points_xy, 1):
        if dist(prev, pt) <= 0.15:
            continue
        yaw = yaw_to_target(prev, pt)
        waypoints.append(Waypoint(pt[0], pt[1], z_safe, yaw, f"safe_route_{idx}"))
        prev = pt
    return waypoints
