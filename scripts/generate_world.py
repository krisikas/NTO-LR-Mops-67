"""Generate a randomized 3-tower power line Gazebo world and ground-truth JSON."""

import argparse
import json
from math import atan2, cos, dist, hypot, pi, sin
from pathlib import Path
import random
from xml.etree import ElementTree as ET

from generate_tower import (
    INSULATOR_LENGTH,
    build_tower,
    element,
    numbers,
    pose,
)

COLORS = ("black", "brown", "red")
COLOR_STATES = {
    "black": "Исправен",
    "brown": "Износ",
    "red": "Дефект",
}

# Local coordinates of wire_attachment_1..4 in tower frame (meters).
WIRE_ATTACHMENTS_LOCAL = (
    (0.60, 0.0, 1.2 - 0.065 - INSULATOR_LENGTH),
    (-0.60, 0.0, 1.2 - 0.065 - INSULATOR_LENGTH),
    (-0.60, 0.0, 0.9 - 0.065 - INSULATOR_LENGTH),
    (0.60, 0.0, 0.9 - 0.065 - INSULATOR_LENGTH),
)

WORLD_Z = 0.005
ARUCO_MIN = 1.5
ARUCO_MAX = 11.8


def aruco_to_gazebo(ax, ay):
    """Convert aruco_map (x, y) to Gazebo (x, y)."""
    return -ax - 0.2, -ay - 0.2


def gazebo_to_aruco(gx, gy):
    """Convert Gazebo (x, y) to aruco_map (x, y)."""
    return -gx - 0.2, -gy - 0.2


def wrap_angle(angle):
    return (angle + pi) % (2 * pi) - pi


def random_insulator_colors(rng):
    """Generate 12 colors (3 towers x 4 insulators) containing all 3 colors."""
    while True:
        flat = [rng.choice(COLORS) for _ in range(12)]
        if set(flat) == set(COLORS):
            return [tuple(flat[i * 4 : (i + 1) * 4]) for i in range(3)]


def random_tower_line(rng):
    """Generate 3 tower positions in aruco_map satisfying task constraints."""
    for _ in range(500):
        total_length = rng.uniform(5.2, 9.8)
        angle = rng.uniform(0, 2 * pi)
        ux, uy = cos(angle), sin(angle)

        # Keep towers inside [ARUCO_MIN, ARUCO_MAX] with margin for crossarms.
        x0 = rng.uniform(ARUCO_MIN, ARUCO_MAX)
        y0 = rng.uniform(ARUCO_MIN, ARUCO_MAX)
        x2 = x0 + total_length * ux
        y2 = y0 + total_length * uy
        if not (ARUCO_MIN <= x2 <= ARUCO_MAX and ARUCO_MIN <= y2 <= ARUCO_MAX):
            continue

        # Middle tower between 1.5 m from first and 1.5 m from last.
        t1 = rng.uniform(1.5, total_length - 1.5)
        lateral = rng.uniform(-0.6, 0.6)
        nx, ny = -uy, ux
        x1 = x0 + t1 * ux + lateral * nx
        y1 = y0 + t1 * uy + lateral * ny
        if not (ARUCO_MIN <= x1 <= ARUCO_MAX and ARUCO_MIN <= y1 <= ARUCO_MAX):
            continue

        if dist((x0, y0), (x1, y1)) < 1.2 or dist((x1, y1), (x2, y2)) < 1.2:
            continue

        # Front face (-Y local) points along -line_dir or +line_dir consistently.
        face_sign = rng.choice((-1.0, 1.0))
        points = [(x0, y0), (x1, y1), (x2, y2)]
        yaws_aruco = []
        for idx in range(3):
            if idx == 0:
                dx, dy = points[1][0] - points[0][0], points[1][1] - points[0][1]
            elif idx == 2:
                dx, dy = points[2][0] - points[1][0], points[2][1] - points[1][1]
            else:
                dx, dy = points[2][0] - points[0][0], points[2][1] - points[0][1]
            line_theta = atan2(dy, dx)
            # Local -Y rotated by yaw_aruco is (sin(yaw), -cos(yaw)).
            # Align local -Y with face_sign * (cos(line_theta), sin(line_theta)):
            yaw_aruco = wrap_angle(line_theta + (pi / 2 if face_sign > 0 else -pi / 2))
            yaws_aruco.append(yaw_aruco)

        return list(zip(points, yaws_aruco))

    raise RuntimeError("Failed to sample valid 3-tower line within ArUco bounds")


def build_wire_span(span_idx, number, start_gz, end_gz, sag=0.07, segments=8):
    """Build a static Gazebo model for one sagging wire between two points."""
    model = ET.Element("model", name=f"wire_span_{span_idx}_{number}")
    element(model, "static", "true")
    link = element(model, "link", name="wire")

    pts = []
    for i in range(segments + 1):
        t = i / segments
        x = start_gz[0] + t * (end_gz[0] - start_gz[0])
        y = start_gz[1] + t * (end_gz[1] - start_gz[1])
        z = start_gz[2] + t * (end_gz[2] - start_gz[2]) - 4.0 * sag * t * (1.0 - t)
        pts.append((x, y, z))

    for i, (a, b) in enumerate(zip(pts, pts[1:]), 1):
        dx, dy, dz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
        length = dist(a, b)
        center = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2, (a[2] + b[2]) / 2)
        pitch = -atan2(dz, hypot(dx, dy))
        yaw = atan2(dy, dx)
        # Cylinder axis in SDF is Z; rotate by +pi/2 around Y after pitch/yaw.
        # Easier: orient using a box with X along the segment.
        visual = element(link, "visual", name=f"seg_{i}")
        pose(visual, center, (0.0, pitch, yaw))
        element(visual, "cast_shadows", "false")
        geom = element(element(visual, "geometry"), "box")
        element(geom, "size", numbers((length + 0.004, 0.008, 0.008)))
        mat = element(visual, "material")
        element(mat, "ambient", "0.14 0.15 0.16 1")
        element(mat, "diffuse", "0.18 0.19 0.20 1")
        element(mat, "specular", "0.1 0.1 0.1 1")
    return model


def transform_point(origin_xy, z0, yaw, local_xyz):
    lx, ly, lz = local_xyz
    c, s = cos(yaw), sin(yaw)
    return (
        origin_xy[0] + lx * c - ly * s,
        origin_xy[1] + lx * s + ly * c,
        z0 + lz,
    )


def generate_world(
    base_world_path: Path,
    output_world_path: Path,
    ground_truth_path: Path,
    seed: int | None = None,
):
    rng = random.Random(seed)
    actual_seed = seed if seed is not None else rng.randrange(0, 2**31 - 1)
    rng = random.Random(actual_seed)

    tree = ET.parse(base_world_path)
    root = tree.getroot()
    world = root.find("world")
    if world is None:
        raise ValueError(f"No <world> element found in {base_world_path}")

    # Remove any existing towers or wires from the template world.
    for child in list(world):
        if child.tag == "include":
            name_el = child.find("name")
            if name_el is not None and name_el.text and name_el.text.startswith("tower_"):
                world.remove(child)
        elif child.tag == "model":
            name = child.get("name", "")
            if name.startswith("tower_") or name.startswith("wire_span_"):
                world.remove(child)

    placements = random_tower_line(rng)
    color_sets = random_insulator_colors(rng)
    models_dir = output_world_path.resolve().parents[1] / "models"

    towers_gt = []
    attachments_gz = []

    for idx, (((ax, ay), yaw_aruco), colors) in enumerate(zip(placements, color_sets), 1):
        tower_id = f"tower_{idx:02d}"
        model_name = f"nto_{tower_id}"
        gx, gy = aruco_to_gazebo(ax, ay)
        yaw_gz = wrap_angle(yaw_aruco + pi)

        tower_dir = models_dir / model_name
        tower_dir.mkdir(parents=True, exist_ok=True)
        tower_el = build_tower(colors)
        tower_el.set("name", model_name)
        tower_sdf = ET.Element("sdf", version="1.9")
        tower_sdf.append(tower_el)
        ET.indent(tower_sdf, space="  ")
        (tower_dir / "model.sdf").write_bytes(
            ET.tostring(tower_sdf, encoding="utf-8", xml_declaration=True) + b"\n"
        )
        (tower_dir / "model.config").write_text(
            f'<?xml version="1.0"?>\n<model>\n  <name>{model_name}</name>\n'
            f'  <version>1.0</version>\n  <sdf version="1.9">model.sdf</sdf>\n</model>\n'
        )

        include_el = ET.Element("include")
        element(include_el, "uri", f"model://{model_name}")
        element(include_el, "name", tower_id)
        pose(include_el, (gx, gy, WORLD_Z), (0.0, 0.0, yaw_gz))
        world.append(include_el)

        tower_att_gz = {}
        insulators_gt = []
        for num, (local_pt, color) in enumerate(zip(WIRE_ATTACHMENTS_LOCAL, colors), 1):
            pt_gz = transform_point((gx, gy), WORLD_Z, yaw_gz, local_pt)
            pt_ax, pt_ay = gazebo_to_aruco(pt_gz[0], pt_gz[1])
            tower_att_gz[num] = pt_gz
            insulators_gt.append({
                "number": num,
                "color": color,
                "state": COLOR_STATES[color],
                "wire_attachment_aruco": {
                    "x": round(pt_ax, 4),
                    "y": round(pt_ay, 4),
                    "z": round(pt_gz[2], 4),
                },
            })

        attachments_gz.append(tower_att_gz)
        # Front face (-Y local) normal in aruco_map: (sin(yaw_aruco), -cos(yaw_aruco))
        towers_gt.append({
            "tower_id": tower_id,
            "base_center_aruco": {"x": round(ax, 4), "y": round(ay, 4)},
            "base_center_gazebo": {"x": round(gx, 4), "y": round(gy, 4), "z": WORLD_Z},
            "yaw_aruco_rad": round(yaw_aruco, 6),
            "yaw_gazebo_rad": round(yaw_gz, 6),
            "front_normal_aruco": {
                "x": round(sin(yaw_aruco), 4),
                "y": round(-cos(yaw_aruco), 4),
            },
            "insulators": insulators_gt,
        })

    wires_gt = []
    for span_idx in (1, 2):
        from_idx = span_idx - 1
        to_idx = span_idx
        for num in range(1, 5):
            p_start_gz = attachments_gz[from_idx][num]
            p_end_gz = attachments_gz[to_idx][num]
            world.append(build_wire_span(span_idx, num, p_start_gz, p_end_gz))
            s_ax, s_ay = gazebo_to_aruco(p_start_gz[0], p_start_gz[1])
            e_ax, e_ay = gazebo_to_aruco(p_end_gz[0], p_end_gz[1])
            wires_gt.append({
                "span": span_idx,
                "number": num,
                "from_tower": f"tower_{from_idx + 1:02d}",
                "to_tower": f"tower_{to_idx + 1:02d}",
                "from_aruco": {"x": round(s_ax, 4), "y": round(s_ay, 4), "z": round(p_start_gz[2], 4)},
                "to_aruco": {"x": round(e_ax, 4), "y": round(e_ay, 4), "z": round(p_end_gz[2], 4)},
            })

    ET.indent(root, space="  ")
    output_world_path.parent.mkdir(parents=True, exist_ok=True)
    output_world_path.write_bytes(ET.tostring(root, encoding="utf-8", xml_declaration=True) + b"\n")

    gt_data = {
        "frame_id": "aruco_map",
        "seed": actual_seed,
        "towers": towers_gt,
        "wires": wires_gt,
    }
    ground_truth_path.parent.mkdir(parents=True, exist_ok=True)
    ground_truth_path.write_text(json.dumps(gt_data, ensure_ascii=False, indent=2) + "\n")
    return gt_data


def main():
    project_dir = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=None, help="Random seed for reproducible generation")
    parser.add_argument(
        "--template",
        type=Path,
        default=project_dir / "worlds/nto_world.sdf",
        help="Template SDF world with aruco_plane",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=project_dir / "worlds/nto_world.sdf",
        help="Output SDF world path",
    )
    parser.add_argument(
        "--ground-truth",
        type=Path,
        default=project_dir / "config/world_ground_truth.json",
        help="Output path for reference world description",
    )
    args = parser.parse_args()

    gt = generate_world(args.template, args.output, args.ground_truth, seed=args.seed)
    print(f"Generated world (seed={gt['seed']}): {args.output}")
    print(f"Saved ground truth: {args.ground_truth}")
    for tower in gt["towers"]:
        colors = [ins["color"] for ins in tower["insulators"]]
        c = tower["base_center_aruco"]
        print(f"  {tower['tower_id']}: aruco=({c['x']:.2f}, {c['y']:.2f}), colors={colors}")


if __name__ == "__main__":
    main()
