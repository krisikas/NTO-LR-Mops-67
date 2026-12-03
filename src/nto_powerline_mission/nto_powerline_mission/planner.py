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
    mid = (lo + hi) / 2.0

    # Walk clockwise around perimeter: Left (+X), Top (-Y), Right (-X), Bottom (+Y).
    return [
        Waypoint(lo, lo, z_scan, 0.0, "квадрат_1_старт"),
        Waypoint(lo, mid, z_scan, 0.0, "квадрат_2_лево"),
        Waypoint(lo, hi, z_scan, 0.0, "квадрат_3_верх_лево"),
        Waypoint(lo, hi, z_scan, -pi / 2, "квадрат_4_поворот_верх"),
        Waypoint(mid, hi, z_scan, -pi / 2, "квадрат_5_верх"),
        Waypoint(hi, hi, z_scan, -pi / 2, "квадрат_6_верх_право"),
        Waypoint(hi, hi, z_scan, pi, "квадрат_7_поворот_право"),
        Waypoint(hi, mid, z_scan, pi, "квадрат_8_право"),
        Waypoint(hi, lo, z_scan, pi, "квадрат_9_низ_право"),
        Waypoint(hi, lo, z_scan, pi / 2, "квадрат_10_поворот_низ"),
        Waypoint(mid, lo, z_scan, pi / 2, "квадрат_11_низ"),
        Waypoint(lo, lo, z_scan, pi / 2, "квадрат_12_финиш"),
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

    front_wp = Waypoint(fx, fy, z_inspect, yaw_to_target((fx, fy), (tx, ty)), "front")
    rear_wp = Waypoint(rx, ry, z_inspect, yaw_to_target((rx, ry), (tx, ty)), "rear")
    return front_wp, rear_wp
