"""Foxglove telemetry for the single-tower inspection."""

from collections import deque
from math import degrees, dist
from time import monotonic

import cv2
import numpy as np
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Point
from nav_msgs.msg import Path
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import ColorRGBA, Float32MultiArray, Header, String
from visualization_msgs.msg import Marker, MarkerArray

from tower_vision import INSULATORS, PLATE_HALF, PLATE_HEIGHT, PLATE_OFFSET, SCAN_VIEWS, z_rotation


DEBUG = "/nto/checkpoint1/debug"
PHASE_TOPIC = "/nto/checkpoint1/phase"
ROUTE_TOPIC = "/nto/checkpoint1/route"
FRAME = "aruco_map"

# OpenCV uses BGR. The same colors are converted explicitly for ROS markers.
INK = (28, 22, 17)
PANEL = (45, 35, 26)
TEXT = (241, 237, 227)
MUTED = (175, 161, 145)
CYAN = (222, 208, 73)
GOLD = (75, 189, 250)
GREEN = (149, 218, 89)
DIM = (119, 109, 101)
PLATE = (255, 161, 95)
COLORS = {"red": (98, 105, 247), "brown": (81, 165, 226), "black": (206, 210, 222)}
LABELS = {"red": "RED", "brown": "BROWN", "black": "BLACK"}


def text(image, label, x, y, size=0.48, color=TEXT, width=1):
    cv2.putText(image, label, (x, y), cv2.FONT_HERSHEY_SIMPLEX, size, color, width, cv2.LINE_AA)


def chip(image, label, x, y, tint, scale=0.40):
    w = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, scale, 1)[0][0] + 14
    x = min(max(x, 0), image.shape[1] - w)
    y = max(y, 21)
    cv2.rectangle(image, (x, y - 20), (x + w, y + 3), INK, -1)
    cv2.line(image, (x, y + 3), (x + w, y + 3), tint, 2)
    text(image, label, x + 7, y - 4, scale, tint)


def polygon(image, points, offset, tint, thickness):
    pixels = np.rint(points + np.array([0, offset])).astype(np.int32)
    cv2.polylines(image, [pixels], True, tint, thickness, cv2.LINE_AA)
    return pixels


def draw_overlay(frame, trace, report, phase, status, stamp):
    height, width = frame.shape[:2]
    header, footer = 58, 96
    image = np.full((height + header + footer, width, 3), INK, np.uint8)
    image[header:header + height] = frame
    text(image, "FRONT CAMERA  /  CV INSPECTION", 14, 23, 0.55, TEXT, 1)
    text(image, phase.upper().replace("_", " "), 14, 46, 0.40, CYAN)
    text(image, f"SIM {stamp:.2f} s", width - 122, 23, 0.39, MUTED)
    if trace:
        for points in trace.candidates:
            polygon(image, points, header, DIM, 1)
        if trace.corners is not None:
            corners = polygon(image, trace.corners, header, PLATE, 2)
            for index, (x, y) in enumerate(corners, 1):
                cv2.circle(image, (x, y), 3, PLATE, -1, cv2.LINE_AA)
                text(image, str(index), x + 4, y - 4, 0.34, PLATE)
            x = corners[:, 0].min()
            y = min(corners[:, 1].max() + 25, header + height - 8)
            chip(image, f"PLATE   {trace.reprojection_px:.2f} px", x, y, PLATE)
        elif report["view"] == "rear" and trace.gates:
            chip(image, "USING SAVED FRONT POSE", 11, header + 31, CYAN)

        for gate in trace.gates:
            left, top, right, bottom = gate.bounds
            tint = COLORS.get(gate.color, GOLD)
            cv2.rectangle(image, (left, top + header), (right - 1, bottom - 1 + header), tint, 2)
            label = f"#{gate.number}  {LABELS.get(gate.color, 'REJECTED')}"
            chip_offset = bottom + header + 24 if gate.number in (3, 4) else top + header - 5
            chip(image, label, left, chip_offset, tint)

    footer_top = height + header
    cv2.line(image, (0, footer_top), (width, footer_top), PANEL, 1)
    text(image, status, 14, footer_top + 22, 0.44, MUTED)
    records = {record["number"]: record["color"] for record in report["insulators"]}
    for number in range(1, 5):
        x = (number - 1) * ((width - 16) // 4) + 8
        w = (width - 16) // 4 - 7
        cv2.rectangle(image, (x, footer_top + 31), (x + w, footer_top + 86), PANEL, -1)
        color = records.get(number)
        tint = COLORS.get(color, DIM)
        cv2.rectangle(image, (x, footer_top + 31), (x + 3, footer_top + 86), tint, -1)
        text(image, f"{number:02d}  {LABELS.get(color, 'PENDING')}", x + 11, footer_top + 54, 0.48, tint)
        for index, view in enumerate(SCAN_VIEWS):
            evidence = report["views"][view].get(number)
            indicator = GREEN if evidence and evidence == color else GOLD if evidence else DIM
            text(image, ("FRONT", "ANGLE", "REAR")[index], x + 11 + 43 * index,
                 footer_top + 76, 0.27, indicator)
    return image


def draw_masks(trace, status):
    image = np.full((390, 700, 3), INK, np.uint8)
    text(image, "BLUE PLATE", 14, 27, 0.54)
    text(image, "CERAMIC COLOR EVIDENCE", 335, 27, 0.54)
    cv2.rectangle(image, (14, 48), (314, 273), PANEL, -1)
    if trace and trace.blue is not None:
        mask = cv2.resize(trace.blue, (300, 225), interpolation=cv2.INTER_NEAREST)
        view = image[48:273, 14:314]
        view[mask > 0] = PLATE
        scale = np.array([300 / trace.blue.shape[1], 225 / trace.blue.shape[0]])
        for points in trace.candidates:
            polygon(view, points * scale, 0, DIM, 1)
        if trace.corners is not None:
            polygon(view, trace.corners * scale, 0, TEXT, 1)
        text(image, f"{len(trace.candidates)} quadrilateral candidate(s)", 14, 296, 0.44, MUTED)
    else:
        label = "Front pose reused from earlier views" if trace else "Waiting for a scan frame"
        text(image, label, 25, 164, 0.43, MUTED)
    text(image, "HSV threshold + morphological close", 14, 320, 0.39, MUTED)
    text(image, status, 14, 361, 0.42, CYAN)

    for column, color in enumerate(COLORS):
        text(image, LABELS[color], 377 + column * 103, 55, 0.42, COLORS[color])
    gates = {gate.number: gate for gate in trace.gates} if trace else {}
    for number in range(1, 5):
        y = 67 + (number - 1) * 69
        gate = gates.get(number)
        text(image, f"#{number}", 337, y + 22, 0.46)
        for column, color in enumerate(COLORS):
            x = 373 + 103 * column
            cv2.rectangle(image, (x, y), (x + 91, y + 40), PANEL, -1)
            if gate is None:
                text(image, "--", x + 33, y + 24, 0.51, DIM)
                continue
            mask = cv2.resize(gate.masks[color].astype(np.uint8), (88, 37), interpolation=cv2.INTER_NEAREST)
            image[y + 2:y + 39, x + 2:x + 90][mask > 0] = COLORS[color]
            if gate.color == color:
                cv2.rectangle(image, (x, y), (x + 91, y + 40), GREEN, 1)
            text(image, f"{gate.scores[color]:.1f} / {gate.threshold:.1f}", x, y + 57, 0.37, MUTED)
    text(image, "Weighted mask score / threshold", 373, 371, 0.39, MUTED)
    return image


def point(values):
    return Point(x=float(values[0]), y=float(values[1]), z=float(values[2]))


def rgba(bgr, alpha=1.0):
    b, g, r = bgr
    return ColorRGBA(r=r / 255, g=g / 255, b=b / 255, a=alpha)


class CheckpointDebug:
    def __init__(self, node, latched, image_qos):
        self.overlay = node.create_publisher(CompressedImage, DEBUG + "/overlay", image_qos)
        self.masks = node.create_publisher(CompressedImage, DEBUG + "/masks", latched)
        self.metrics = node.create_publisher(Float32MultiArray, DEBUG + "/metrics", 10)
        self.diagnostics = node.create_publisher(DiagnosticArray, DEBUG + "/status", latched)
        self.markers = node.create_publisher(MarkerArray, DEBUG + "/scene", latched)
        node.create_subscription(String, PHASE_TOPIC, self.set_phase, latched)
        node.create_subscription(Path, ROUTE_TOPIC, self.set_route, latched)
        self.phase = "PREFLIGHT"
        self.route = []
        self.track = deque(maxlen=1200)
        self.previous_pose = None
        self.last_scene = 0.0
        self.last_image = None
        self.last_masks = None
        self.last_sample = None
        self.sample_view = None

    def set_phase(self, msg):
        self.phase = msg.data

    def set_route(self, msg):
        if msg.header.frame_id == FRAME:
            self.route = [(p.pose.position.x, p.pose.position.y, p.pose.position.z) for p in msg.poses]

    def reset(self):
        self.track.clear()
        self.previous_pose = None
        self.route = []
        self.last_image = None
        self.last_masks = None
        self.last_sample = None
        self.sample_view = None

    def send_jpeg(self, publisher, image, header):
        ok, jpeg = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 88])
        if ok:
            publisher.publish(CompressedImage(header=header, format="jpeg", data=jpeg.tobytes()))

    def publish(self, converter, image, sample, report, pose, tracking, wait_status, pose_count):
        if image is None:
            self.publish_status(Header(frame_id=FRAME), report, None, None, pose,
                                "Waiting for front camera", pose_count)
            return
        scan = report["view"] in SCAN_VIEWS
        if sample is not None:
            self.last_sample = sample
            self.sample_view = report["view"]
        if not scan or report["view"] != self.sample_view:
            self.last_sample = None
        image_stamp = image.header.stamp.sec + image.header.stamp.nanosec * 1e-9
        sample_age = None
        display_sample = self.last_sample
        if display_sample:
            stamp = display_sample.image.header.stamp
            sample_age = max(0., image_stamp - (stamp.sec + stamp.nanosec * 1e-9))
            if sample_age > 0.45:
                display_sample = None
        trace = display_sample.trace if display_sample else None
        if display_sample:
            header = display_sample.image.header
            bgr = display_sample.bgr
            status = trace.status
        else:
            header = image.header
            bgr = None
            status = wait_status if scan else "Scan idle  /  camera preview"
        camera_stamp = header.stamp
        stamp = camera_stamp.sec + camera_stamp.nanosec * 1e-9
        key = (stamp, self.phase, status)
        if key != self.last_image:
            self.last_image = key
            if self.overlay.get_subscription_count():
                bgr = bgr if bgr is not None else converter.imgmsg_to_cv2(image, "bgr8")
                self.send_jpeg(self.overlay, draw_overlay(bgr, trace, report, self.phase, status, stamp), header)
        mask_key = (stamp if trace else None, self.phase, status)
        if mask_key != self.last_masks:
            self.last_masks = mask_key
            self.send_jpeg(self.masks, draw_masks(trace, status), header)

        self.publish_status(header, report, trace, display_sample, pose, status, pose_count, sample_age)
        now = monotonic()
        if now - self.last_scene >= 0.28:
            self.last_scene = now
            self.publish_scene(header, report, display_sample, pose, tracking)

    def publish_status(self, header, report, trace, sample, pose, status, pose_count, sample_age=None):
        reprojection = trace.reprojection_px if trace and trace.reprojection_px is not None else float("nan")
        sync_ms = sample.aruco_delta_ms if sample else float("nan")
        self.metrics.publish(Float32MultiArray(data=[reprojection, sync_ms, float(len(report["insulators"]))]))
        fields = [
            ("phase", self.phase), ("view", report["view"]), ("aruco_map / camera TF", "matched" if trace else "waiting" if report["view"] in SCAN_VIEWS else "idle"),
            ("camera / ArUco delta", f"{sync_ms:.1f} ms" if sample else "—"),
            ("valid plate poses", str(pose_count)),
            ("rear confirmed", str(report["rear_confirmed"]).lower()),
        ]
        if pose:
            fields.append(("tower in aruco_map", f"x={pose.x:.3f} m, y={pose.y:.3f} m, yaw={degrees(pose.yaw):.1f}°"))
        if sample_age is not None:
            fields.append(("age of last inspected frame", f"{sample_age * 1000:.0f} ms"))
        if trace and trace.sample:
            fields.append(("current plate solve", f"x={trace.sample.x:.3f} m, y={trace.sample.y:.3f} m"))
            fields.append(("reprojection error", f"{reprojection:.2f} px"))
        if trace and trace.facing is not None:
            fields.append(("view alignment cosine", f"{trace.facing:.3f}"))
        status_list = [DiagnosticStatus(
            name="Checkpoint 1 / inspection", level=DiagnosticStatus.OK if trace or report["view"] == "idle" else DiagnosticStatus.WARN,
            message=status, hardware_id="tower_01",
            values=[KeyValue(key=k, value=v) for k, v in fields],
        )]
        if trace:
            for gate in trace.gates:
                status_list.append(DiagnosticStatus(
                    name=f"Insulator {gate.number}", level=DiagnosticStatus.OK if gate.color else DiagnosticStatus.WARN,
                    message=gate.color or "Below threshold", hardware_id="tower_01",
                    values=[KeyValue(key=k, value=f"{v:.2f}") for k, v in
                            (*gate.scores.items(), ("threshold", gate.threshold))],
                ))
        self.diagnostics.publish(DiagnosticArray(header=header, status=status_list))

    def publish_scene(self, header, report, sample, pose, tracking):
        scene_header = Header(stamp=header.stamp, frame_id=FRAME)
        markers = [Marker(header=scene_header, action=Marker.DELETEALL)]

        def marker(name, kind, scale, color, xyz=(0, 0, 0), points=(), label="", alpha=1.0):
            m = Marker(header=scene_header, id=len(markers), ns=name, type=kind, action=Marker.ADD)
            m.pose.position = point(xyz)
            m.pose.orientation.w = 1.0
            m.scale.x, m.scale.y, m.scale.z = scale
            m.color = rgba(color, alpha)
            m.points = [point(p) for p in points]
            m.text = label
            markers.append(m)

        if self.route:
            marker("Planned route", Marker.LINE_STRIP, (0.045, 0., 0.), GOLD, points=self.route, alpha=0.76)
            marker("Waypoints", Marker.SPHERE_LIST, (0.13, 0.13, 0.13), GOLD, points=self.route)
        if tracking:
            stamp, xyz, heading = tracking
            if self.previous_pose:
                previous_stamp, previous_xyz = self.previous_pose
                if 0 < stamp - previous_stamp < 0.6 and dist(previous_xyz, xyz) < 0.70:
                    self.track.extend((previous_xyz, xyz))
            self.previous_pose = stamp, xyz
            marker("ArUco pose", Marker.ARROW, (0.075, 0.16, 0.14), CYAN,
                   points=(xyz, np.asarray(xyz) + 0.5 * heading))
        if self.track:
            marker("ArUco track", Marker.LINE_LIST, (0.052, 0., 0.), CYAN, points=self.track)
        if pose:
            origin = np.array([pose.x, pose.y, 0.0])
            orientation = z_rotation(pose.yaw)
            ceramic = INSULATORS @ orientation.T + origin
            front = -orientation[:, 1]
            panel = origin + front * PLATE_OFFSET + np.array([0, 0, PLATE_HEIGHT])
            marker("Base center", Marker.CYLINDER, (0.20, 0.20, 0.03), CYAN, xyz=origin)
            marker("Tower center", Marker.LINE_STRIP, (0.035, 0., 0.), MUTED,
                   points=(origin, origin + np.array([0, 0, 1.5])))
            marker("Blue plate normal", Marker.ARROW, (0.04, 0.10, 0.12), PLATE,
                   points=(panel, panel + 0.46 * front))
            corners = [panel + sx * PLATE_HALF * orientation[:, 0] + np.array([0, 0, sy * PLATE_HALF])
                       for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1), (-1, -1))]
            marker("Estimated blue plate", Marker.LINE_STRIP, (0.03, 0., 0.), PLATE, points=corners)
            records = {record["number"]: record["color"] for record in report["insulators"]}
            for number, center in enumerate(ceramic, 1):
                color = records.get(number)
                marker("Estimated insulators", Marker.SPHERE, (0.10, 0.10, 0.10),
                       COLORS.get(color, DIM), xyz=center)
                marker("Insulator labels", Marker.TEXT_VIEW_FACING, (0., 0., 0.12), TEXT,
                       xyz=center + np.array([0, 0, 0.1]), label=f"{number} {LABELS.get(color, '?')}")
        if sample:
            height, width = sample.bgr.shape[:2]
            corners = np.array([[0, 0, 1], [width, 0, 1], [width, height, 1], [0, height, 1]], dtype=float)
            rays = (corners @ np.linalg.inv(sample.intrinsics).T) * 0.65
            corners = rays @ sample.camera_rotation.T + sample.camera_position
            origin = sample.camera_position
            lines = [p for corner, next_corner in zip(corners, np.roll(corners, -1, axis=0))
                     for p in (origin, corner, corner, next_corner)]
            marker("Front camera frustum", Marker.LINE_LIST, (0.026, 0., 0.), GREEN,
                   points=lines, alpha=0.8)
        self.markers.publish(MarkerArray(markers=markers))
