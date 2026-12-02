"""Build the reusable Gazebo transmission tower and its hardware meshes."""

from math import atan2, cos, dist, hypot, pi, sin, tau
from pathlib import Path
from xml.etree import ElementTree as ET


MODEL_URI = "model://nto_tower"
HEIGHT = 1.50
BASE_HALF = 0.30
TOP_HALF = 0.10
CROSSARM_HALF = 0.60
PLATE_SIZE = 0.20
PLATE_HEIGHT = 0.60
INSULATOR_LENGTH = 0.15
INSULATOR_DIAMETER = 0.10
DEFAULT_COLORS = ("black", "brown", "red", "black")

FOOT_SIZE = 0.084
FOOT_TOP = 0.012
LEG_BASE = BASE_HALF - FOOT_SIZE / 2
CAP_THICKNESS = 0.030
LEG_TOP = TOP_HALF - CAP_THICKNESS / 2
CAP_Z = HEIGHT - CAP_THICKNESS / 2

# Base color, metalness, roughness. Alpha is always opaque.
MATERIALS = {
    "steel": ((0.49, 0.51, 0.54), 0.38, 0.56),
    "brace": ((0.41, 0.43, 0.46), 0.32, 0.61),
    "plate": ((0.36, 0.38, 0.40), 0.28, 0.59),
    "hardware": ((0.59, 0.61, 0.63), 0.42, 0.45),
    "blue": ((0.008, 0.095, 0.94), 0.0, 0.42),
    "black": ((0.023, 0.026, 0.030), 0.0, 0.42),
    "brown": ((0.28, 0.104, 0.043), 0.0, 0.38),
    "red": ((0.72, 0.020, 0.025), 0.0, 0.38),
}

CORNERS = ((1, 1), (-1, 1), (-1, -1), (1, -1))
LEVELS = (0.075, 0.320, 0.580, 0.820, 1.045, 1.285, CAP_Z)


def element(parent, tag, value=None, **attributes):
    child = ET.SubElement(parent, tag, attributes)
    if value is not None:
        child.text = value
    return child


def numbers(values):
    return " ".join(f"{value:.8g}" for value in values)


def pose(parent, center, angles=(0, 0, 0)):
    element(parent, "pose", numbers((*center, *angles)))


def geometry(parent, shape, **values):
    shape_node = element(element(parent, "geometry"), shape)
    for name, value in values.items():
        element(shape_node, name, value)


def part(link, name, center, angles, material, shape, solid=False, **values):
    visual = element(link, "visual", name=name)
    pose(visual, center, angles)
    geometry(visual, shape, **values)
    rgb, metalness, roughness = MATERIALS[material]
    appearance = element(visual, "material")
    element(appearance, "ambient", numbers((*rgb, 1)))
    element(appearance, "diffuse", numbers((*rgb, 1)))
    element(appearance, "specular", "0.24 0.24 0.24 1")
    metal = element(element(appearance, "pbr"), "metal")
    element(metal, "metalness", str(metalness))
    element(metal, "roughness", str(roughness))

    if solid:
        collider(link, name, center, angles, shape, **values)


def collider(link, name, center, angles, shape, **values):
    collision = element(link, "collision", name=f"{name}_collision")
    pose(collision, center, angles)
    geometry(collision, shape, **values)


def box(link, name, center, size, material, angles=(0, 0, 0), solid=False):
    part(link, name, center, angles, material, "box", solid, size=numbers(size))


def cylinder(link, name, center, radius, length, material, angles=(0, 0, 0)):
    part(link, name, center, angles, material, "cylinder",
         radius=str(radius), length=str(length))


def mesh(link, name, center, asset, material, scale=(1, 1, 1), angles=(0, 0, 0)):
    part(link, name, center, angles, material, "mesh",
         uri=f"{MODEL_URI}/{asset}.obj", scale=numbers(scale))


def beam(link, name, start, end, width, depth, material, solid=False):
    dx, dy, dz = (end_axis - start_axis for start_axis, end_axis in zip(start, end))
    center = tuple((a + b) / 2 for a, b in zip(start, end))
    angles = (0, -atan2(dz, hypot(dx, dy)), atan2(dy, dx))
    box(link, name, center, (dist(start, end), width, depth), material, angles, solid)


def leg_at(sx, sy, z):
    half = LEG_BASE + (LEG_TOP - LEG_BASE) * (z - FOOT_TOP) / (CAP_Z - FOOT_TOP)
    return sx * half, sy * half, z


def bolt(link, name, center, radius, height, angles=(0, 0, 0)):
    mesh(link, name, center, "bolt", "hardware", (radius, radius, height), angles)


def build_frame(frame):
    for index, (sx, sy) in enumerate(CORNERS, 1):
        x, y, _ = leg_at(sx, sy, FOOT_TOP)
        box(frame, f"foot_{index}", (x, y, FOOT_TOP / 2),
            (FOOT_SIZE, FOOT_SIZE, FOOT_TOP), "plate", solid=True)
        beam(frame, f"leg_{index}", (x, y, FOOT_TOP),
             leg_at(sx, sy, CAP_Z), 0.034, 0.034, "steel", solid=True)
        for anchor, (dx, dy) in enumerate(CORNERS, 1):
            center = (x + 0.029 * dx, y + 0.029 * dy, FOOT_TOP)
            cylinder(frame, f"washer_{index}_{anchor}", center, 0.0075, 0.003, "brace")
            bolt(frame, f"anchor_{index}_{anchor}", (*center[:2], FOOT_TOP + 0.001),
                 0.006, 0.008)
        for axis, (dx, dy) in enumerate(((sx, 0), (0, sy)), 1):
            beam(frame, f"foot_stiffener_{index}_{axis}",
                 (x + dx * 0.035, y + dy * 0.035, FOOT_TOP),
                 (x, y, 0.057), 0.014, 0.013, "brace")
        cap_x, cap_y, _ = leg_at(sx, sy, CAP_Z)
        box(frame, f"crown_corner_{index}", (cap_x, cap_y, CAP_Z),
            (CAP_THICKNESS, CAP_THICKNESS, CAP_THICKNESS), "plate")

    for face, (first, second) in enumerate(zip(CORNERS, CORNERS[1:] + CORNERS[:1]), 1):
        nx, ny = ((first[0] + second[0]) / 2, (first[1] + second[1]) / 2)
        bolt_angles = (-ny * pi / 2, nx * pi / 2, 0)
        for level, z in enumerate(LEVELS, 1):
            a, b = leg_at(*first, z), leg_at(*second, z)
            crown = level == len(LEVELS)
            beam(frame, f"tie_{face}_{level}", a, b,
                 CAP_THICKNESS if crown else 0.023,
                 CAP_THICKNESS if crown else 0.024, "steel", solid=True)
            for end, (x, y, _) in enumerate((a, b), 1):
                head_z = z - 0.006 if crown else z
                face_offset = 0.0155 if crown else 0.018
                bolt(frame, f"tie_bolt_{face}_{level}_{end}",
                     (x + nx * face_offset, y + ny * face_offset, head_z),
                     0.0055, 0.0035, bolt_angles)

        for section, (lo, hi) in enumerate(zip(LEVELS, LEVELS[1:]), 1):
            for index, (a, b, inset) in enumerate(
                ((first, second, 0.003), (second, first, -0.008)), 1
            ):
                start = leg_at(*a, lo)
                end = leg_at(*b, hi)
                start = (start[0] + nx * inset, start[1] + ny * inset, start[2])
                end = (end[0] + nx * inset, end[1] + ny * inset, end[2])
                beam(frame, f"diagonal_{face}_{section}_{index}", start, end,
                     0.014, 0.014, "brace")


def build_plate(frame):
    front_y = -0.242
    box(frame, "identification_plate_back",
        (0, front_y + 0.004, PLATE_HEIGHT), (PLATE_SIZE, 0.008, PLATE_SIZE),
        "plate", solid=True)
    mesh(frame, "identification_plate_blue_face",
         (0, front_y - 0.00015, PLATE_HEIGHT), "plate_face", "blue",
         (PLATE_SIZE, 1, PLATE_SIZE))

    for row, z in enumerate((0.537, 0.663), 1):
        beam(frame, f"board_mount_rail_{row}", leg_at(-1, -1, z),
             leg_at(1, -1, z), 0.016, 0.016, "steel")
        for column, x in enumerate((-0.076, 0.076), 1):
            _, inner_y, _ = leg_at(-1, -1, z)
            beam(frame, f"board_standoff_{row}_{column}", (x, inner_y, z),
                 (x, front_y + 0.005, z), 0.012, 0.013, "hardware")
            bolt(frame, f"board_screw_{row}_{column}", (x, front_y - 0.0002, z),
                 0.005, 0.0025, (pi / 2, 0, 0))


def build_crossarm(frame, number, side, z):
    tip_x = side * CROSSARM_HALF
    tip_z = z - 0.018
    for sy, face in ((-1, "front"), (1, "rear")):
        root = leg_at(side, sy, z)
        lower_root = leg_at(side, sy, z - 0.168)
        tip = (tip_x - side * 0.007, sy * 0.015, z)
        prefix = f"arm_{number}_{face}"
        beam(frame, f"{prefix}_chord", root, tip, 0.024, 0.026, "steel", solid=True)
        beam(frame, f"{prefix}_stay", lower_root, (*tip[:2], tip_z),
             0.021, 0.020, "steel", solid=True)
        for index, amount in enumerate((0.38, 0.65), 1):
            upper = tuple(a + amount * (b - a) for a, b in zip(root, tip))
            bottom_tip = (*tip[:2], tip_z)
            if index == 1:
                amount += 0.18
            lower = tuple(a + amount * (b - a) for a, b in zip(lower_root, bottom_tip))
            beam(frame, f"{prefix}_web_{index}", upper, lower, 0.013, 0.014, "brace")

        for end, point in (("top", root), ("bottom", lower_root)):
            x, y, height = point
            box(frame, f"{prefix}_{end}_gusset", (x + side * 0.010, y + sy * 0.018, height),
                (0.075, 0.009, 0.064), "plate")
            for index, offset in enumerate((-0.019, 0.019), 1):
                bolt(frame, f"{prefix}_{end}_bolt_{index}",
                     (x + side * 0.010 + offset, y + sy * 0.023, height),
                     0.006, 0.005, (-sy * pi / 2, 0, 0))

    box(frame, f"arm_{number}_end_plate", (tip_x - side * 0.012, 0, z - 0.006),
        (0.024, 0.061, 0.041), "plate", solid=True)
    for face, sy in (("front", -1), ("rear", 1)):
        bolt(frame, f"arm_{number}_end_bolt_{face}", (tip_x - side * 0.013, sy * 0.031, z),
             0.0058, 0.0045, (-sy * pi / 2, 0, 0))
    cylinder(frame, f"arm_{number}_hanger_shank", (tip_x, 0, z - 0.026),
             0.009, 0.022, "hardware")
    mesh(frame, f"arm_{number}_hanger_eye", (tip_x, 0, z - 0.041), "eye",
         "hardware", angles=(pi / 2, 0, 0))
    return tip_x, 0, z - 0.065


def build_insulator(tower, number, center, color):
    link = element(tower, "link", name=f"insulator_{number}")
    pose(link, center)
    mesh(link, "upper_eye", (0, 0, 0.007), "eye", "hardware", angles=(0, pi / 2, 0))
    cylinder(link, "upper_ferrule", (0, 0, -0.008), 0.020, 0.016, "hardware")
    cylinder(link, "upper_ferrule_band", (0, 0, -0.014), 0.022, 0.005, "plate")
    mesh(link, "ceramic", (0, 0, 0), "ceramic", color)
    cylinder(link, "lower_ferrule", (0, 0, -0.126), 0.019, 0.011, "hardware")
    bolt(link, "lower_ferrule_nut", (0, 0, -0.134), 0.018, 0.008)
    cylinder(link, "wire_clamp", (0, 0, -0.140), 0.010, 0.040,
             "hardware", angles=(pi / 2, 0, 0))
    for side in (-1, 1):
        cylinder(link, f"clamp_pin_{side}", (0, side * 0.020, -0.140), 0.007,
                 0.010, "plate", angles=(pi / 2, 0, 0))
    collider(link, "ceramic_envelope", (0, 0, -INSULATOR_LENGTH / 2), (0, 0, 0),
             "cylinder", radius=str(INSULATOR_DIAMETER / 2), length=str(INSULATOR_LENGTH))
    attachment = element(tower, "frame", name=f"wire_attachment_{number}",
                         attached_to=f"insulator_{number}")
    pose(attachment, (0, 0, -INSULATOR_LENGTH))


def build_tower(colors=DEFAULT_COLORS):
    """Return the tower SDF model. Colors are indexed by insulator number."""
    if len(colors) != 4 or any(color not in ("black", "brown", "red") for color in colors):
        raise ValueError("Provide four insulator colors selected from black, brown and red")

    model = ET.Element("model", name="nto_tower", canonical_link="lattice")
    element(model, "static", "true")
    frame = element(model, "link", name="lattice")
    build_frame(frame)
    build_plate(frame)

    # Facing the blue plate on local -Y, local +X is on the viewer's right.
    positions = ((1, 1.2), (-1, 1.2), (-1, 0.9), (1, 0.9))
    for number, ((side, z), color) in enumerate(zip(positions, colors), 1):
        anchor = build_crossarm(frame, number, side, z)
        build_insulator(model, number, anchor, color)
    return model


def write_revolved_mesh(path, profile, segments, closed=False, smooth=True):
    """Revolve a sequence of (radius, z) around Z."""
    vertices = []
    normals = []
    for radius, z in profile:
        for i in range(segments):
            angle = tau * i / segments
            vertices.append((radius * cos(angle), radius * sin(angle), z))

    if smooth:
        for ring in range(len(profile)):
            lower = (ring - 1) % len(profile) if closed else max(0, ring - 1)
            upper = (ring + 1) % len(profile) if closed else min(len(profile) - 1, ring + 1)
            dr, dz = (b - a for a, b in zip(profile[lower], profile[upper]))
            length = hypot(dr, dz)
            for i in range(segments):
                angle = tau * i / segments
                normals.append((dz * cos(angle) / length, dz * sin(angle) / length, -dr / length))

    faces = []
    for ring in range(len(profile) if closed else len(profile) - 1):
        next_ring = (ring + 1) % len(profile)
        for i in range(segments):
            j = (i + 1) % segments
            indices = (ring * segments + i, ring * segments + j,
                       next_ring * segments + j, next_ring * segments + i)
            if smooth:
                face = (f"{index + 1}//{index + 1}" for index in indices)
            else:
                angle = tau * (i + 0.5) / segments
                dr, dz = (b - a for a, b in zip(profile[ring], profile[next_ring]))
                dr *= cos(pi / segments)
                length = hypot(dr, dz)
                normals.append((dz * cos(angle) / length, dz * sin(angle) / length, -dr / length))
                face = (f"{index + 1}//{len(normals)}" for index in indices)
            faces.append("f " + " ".join(face))
    if not closed:
        normals.append((0, 0, -1))
        faces.append("f " + " ".join(f"{i}//{len(normals)}" for i in range(segments, 0, -1)))
        normals.append((0, 0, 1))
        first = (len(profile) - 1) * segments + 1
        faces.append("f " + " ".join(f"{i}//{len(normals)}" for i in range(first, first + segments)))
    lines = [f"v {numbers(vertex)}" for vertex in vertices]
    lines.extend(f"vn {numbers(normal)}" for normal in normals)
    path.write_text("\n".join(lines + faces) + "\n")


def build_meshes(model_dir):
    ceramic = [(0.018, -0.124), (0.022, -0.119), (0.023, -0.113)]
    for lip_z in (-0.108, -0.080, -0.052, -0.024):
        ceramic.extend(
            (radius, lip_z + dz)
            for radius, dz in (
                (0.026, -0.004), (0.044, -0.003), (0.049, -0.001),
                (INSULATOR_DIAMETER / 2, 0), (0.049, 0.002),
                (0.044, 0.005), (0.031, 0.010), (0.023, 0.013),
            )
        )
    ceramic.append((0.018, -0.009))
    write_revolved_mesh(model_dir / "ceramic.obj", ceramic, 48)
    # The ring's major radius is 13 mm and its tube is 4.5 mm.
    eye = [
        (0.013 + 0.0045 * cos(tau * i / 12), 0.0045 * sin(tau * i / 12))
        for i in range(12)
    ]
    write_revolved_mesh(model_dir / "eye.obj", eye, 32, closed=True)
    write_revolved_mesh(model_dir / "bolt.obj",
                        ((0.84, 0), (1, 0.15), (1, 0.77), (0.82, 1)), 6, smooth=False)
    (model_dir / "plate_face.obj").write_text(
        "v -0.5 0 -0.5\nv 0.5 0 -0.5\nv 0.5 0 0.5\nv -0.5 0 0.5\n"
        "vn 0 -1 0\nf 1//1 2//1 3//1 4//1\n"
    )


def main():
    model_dir = Path(__file__).resolve().parents[1] / "models" / "nto_tower"
    model_dir.mkdir(parents=True, exist_ok=True)
    build_meshes(model_dir)
    sdf = ET.Element("sdf", version="1.9")
    sdf.append(build_tower())
    ET.indent(sdf, space="  ")
    (model_dir / "model.sdf").write_bytes(ET.tostring(sdf, encoding="utf-8", xml_declaration=True) + b"\n")


if __name__ == "__main__":
    main()
