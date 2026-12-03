"""ROS 2 node for multi-tower detection, insulator classification, and debug output."""

from collections import deque
from datetime import datetime
import json
from math import cos, sin
from pathlib import Path

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import Point, PoseStamped
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import ColorRGBA, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from .vision_core import INSULATORS, MultiTowerTracker


LATCHED_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def stamp_ns(stamp) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def vec_xyz(vector) -> np.ndarray:
    return np.array([vector.x, vector.y, vector.z], dtype=np.float64)


def quat_to_rot(q) -> np.ndarray:
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=np.float64)


class TowerInspectorNode(Node):
    """Process front camera frames + ArUco poses + TF into /insulators."""

    def __init__(self):
        super().__init__("tower_inspector_node")

        self.declare_parameter("front_camera_topic", "/front_camera/camera")
        self.declare_parameter("aruco_pose_topic", "/aruco_tracker/pose")
        self.declare_parameter("insulators_topic", "/insulators")
        self.declare_parameter("towers_topic", "/nto/towers_detected")
        self.declare_parameter("debug_image_topic", "/nto/vision/debug_image")
        self.declare_parameter("sync_window_ms", 100.0)
        self.declare_parameter("cluster_radius_m", 1.15)
        self.declare_parameter("confirm_samples", 3)
        self.declare_parameter("max_towers", 3)
        self.declare_parameter("max_insulator_distance", 3.5)
        self.declare_parameter("save_debug_artifacts", True)
        self.declare_parameter("debug_output_dir", "debug_runs")

        front_base = str(self.get_parameter("front_camera_topic").value).rstrip("/")
        aruco_topic = str(self.get_parameter("aruco_pose_topic").value)
        insulators_topic = str(self.get_parameter("insulators_topic").value)
        towers_topic = str(self.get_parameter("towers_topic").value)
        debug_topic = str(self.get_parameter("debug_image_topic").value)

        self.sync_window_ns = int(float(self.get_parameter("sync_window_ms").value) * 1_000_000)
        self.save_artifacts = bool(self.get_parameter("save_debug_artifacts").value)
        base_debug_dir = Path(str(self.get_parameter("debug_output_dir").value))
        self.run_dir = base_debug_dir / datetime.now().strftime("run_%Y%m%d_%H%M%S")
        if self.save_artifacts:
            try:
                self.run_dir.mkdir(parents=True, exist_ok=True)
                self.get_logger().info(f"[VISION] Артефакты отладки будут сохраняться в: {self.run_dir}")
            except OSError as exc:
                self.save_artifacts = False
                self.get_logger().warning(f"[VISION] Не удалось создать {self.run_dir}: {exc}")

        self.tracker = MultiTowerTracker(
            cluster_radius_m=float(self.get_parameter("cluster_radius_m").value),
            confirm_samples=int(self.get_parameter("confirm_samples").value),
            max_insulator_distance=float(self.get_parameter("max_insulator_distance").value),
            require_inspect_gate=True,
            max_towers=int(self.get_parameter("max_towers").value),
        )

        self.tf_buffer = Buffer(node=self)
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.bridge = CvBridge()

        self.images = deque(maxlen=15)
        self.intrinsics = deque(maxlen=25)
        self.aruco_poses = deque(maxlen=40)
        self.last_processed_ns = -1
        self.last_insulators_json = ""
        self.last_towers_json = ""
        self._logged_confirmations: set[tuple[str, str]] = set()
        self._saved_snapshots: set[tuple[str, str]] = set()
        self._last_wait_log = 0.0

        self.insulators_pub = self.create_publisher(String, insulators_topic, LATCHED_QOS)
        self.towers_pub = self.create_publisher(String, towers_topic, LATCHED_QOS)
        self.markers_pub = self.create_publisher(MarkerArray, "/nto/vision/markers", LATCHED_QOS)
        self.debug_pub = self.create_publisher(Image, debug_topic, qos_profile_sensor_data)

        self.create_subscription(
            Image, f"{front_base}/image_raw", self.on_image, qos_profile_sensor_data
        )
        self.create_subscription(
            CameraInfo, f"{front_base}/camera_info", self.on_info, qos_profile_sensor_data
        )
        self.create_subscription(
            PoseStamped, aruco_topic, self.on_aruco_pose, qos_profile_sensor_data
        )
        self.create_subscription(
            String, "/nto/vision/inspect_target", self.on_inspect_target, LATCHED_QOS
        )
        self.create_service(Trigger, "/nto/vision/reset", self.on_reset)
        self.create_timer(0.10, self.process)

        self.publish_outputs()
        self.get_logger().info(
            f"[VISION] Нода распознавания запущена. Камера={front_base}, публикация={insulators_topic}"
        )

    def on_image(self, msg: Image):
        self.images.append(msg)

    def on_info(self, msg: CameraInfo):
        self.intrinsics.append(msg)

    def on_aruco_pose(self, msg: PoseStamped):
        self.aruco_poses.append(msg)

    def on_inspect_target(self, msg: String):
        target = msg.data.strip() or None
        self.tracker.set_inspect_target(target)
        if target:
            self.get_logger().info(f"[VISION] Разрешена запись изоляторов для {target}")
        else:
            self.get_logger().info("[VISION] Запись изоляторов на паузе (режим перелёта/выравнивания)")

    def on_reset(self, _request, response):
        self.tracker.reset()
        self.last_insulators_json = ""
        self.last_towers_json = ""
        self._logged_confirmations.clear()
        self._saved_snapshots.clear()
        self.publish_outputs()
        self.get_logger().info("[VISION] Состояние трекера опор сброшено перед новой миссией.")
        response.success = True
        response.message = "Vision tracker reset"
        return response

    def _lookup_camera_extrinsic(self, frame_id: str, stamp: Time):
        try:
            return self.tf_buffer.lookup_transform("base_link", frame_id, stamp).transform
        except TransformException:
            try:
                return self.tf_buffer.lookup_transform("base_link", frame_id, Time()).transform
            except TransformException:
                return None

    def publish_outputs(self):
        ins_payload = self.tracker.build_insulators_payload()
        ins_json = json.dumps(ins_payload, ensure_ascii=False)
        if ins_json != self.last_insulators_json:
            self.insulators_pub.publish(String(data=ins_json))
            self.last_insulators_json = ins_json
            if self.save_artifacts and ins_payload["insulators"]:
                (self.run_dir / "latest_insulators.json").write_text(
                    json.dumps(ins_payload, ensure_ascii=False, indent=2) + "\n"
                )

        towers_payload = self.tracker.build_towers_payload()
        towers_json = json.dumps(towers_payload, ensure_ascii=False)
        if towers_json != self.last_towers_json:
            self.towers_pub.publish(String(data=towers_json))
            self.last_towers_json = towers_json
            self.publish_foxglove_markers(ins_payload)

    def publish_foxglove_markers(self, ins_payload: dict):
        """Publish 3D tower + blue plate + insulator markers in aruco_map for Foxglove."""
        stamp = self.get_clock().now().to_msg()
        markers = MarkerArray()

        clear = Marker()
        clear.header.frame_id = "aruco_map"
        clear.header.stamp = stamp
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)

        color_rgba = {
            "black": ColorRGBA(r=0.12, g=0.12, b=0.14, a=1.0),
            "brown": ColorRGBA(r=0.65, g=0.30, b=0.10, a=1.0),
            "red": ColorRGBA(r=0.92, g=0.14, b=0.14, a=1.0),
        }
        ins_by_tower = {
            (r["tower_id"], r["number"]): r["color"] for r in ins_payload.get("insulators", [])
        }

        for idx, track in enumerate(sorted(self.tracker.confirmed_tracks, key=lambda t: t.tower_id or "")):
            pose = track.estimate_pose()
            if pose is None or track.tower_id is None:
                continue
            tid = track.tower_id
            base_id = idx * 20
            c_yaw, s_yaw = cos(pose.yaw), sin(pose.yaw)

            def make_marker(mid: int, mtype: int, scale: tuple, rgba: ColorRGBA) -> Marker:
                m = Marker()
                m.header.frame_id = "aruco_map"
                m.header.stamp = stamp
                m.ns = tid
                m.id = base_id + mid
                m.type = mtype
                m.action = Marker.ADD
                m.scale.x, m.scale.y, m.scale.z = scale
                m.color = rgba
                return m

            # Tower body
            body = make_marker(1, Marker.CUBE, (0.36, 0.36, 1.50), ColorRGBA(r=0.58, g=0.60, b=0.63, a=0.85))
            body.pose.position.x, body.pose.position.y, body.pose.position.z = pose.x, pose.y, 0.75
            body.pose.orientation.z, body.pose.orientation.w = sin(pose.yaw / 2), cos(pose.yaw / 2)
            markers.markers.append(body)

            # Upper & lower crossarm bars
            for arm_idx, arm_z in ((2, 1.20), (3, 0.90)):
                arm = make_marker(arm_idx, Marker.CUBE, (1.20, 0.08, 0.06), ColorRGBA(r=0.68, g=0.70, b=0.72, a=0.9))
                arm.pose.position.x, arm.pose.position.y, arm.pose.position.z = pose.x, pose.y, arm_z
                arm.pose.orientation.z, arm.pose.orientation.w = sin(pose.yaw / 2), cos(pose.yaw / 2)
                markers.markers.append(arm)

            # Blue plate on local -Y (front_normal)
            plate = make_marker(4, Marker.CUBE, (0.20, 0.04, 0.20), ColorRGBA(r=0.05, g=0.35, b=0.98, a=1.0))
            plate.pose.position.x = pose.x + 0.24 * s_yaw
            plate.pose.position.y = pose.y - 0.24 * c_yaw
            plate.pose.position.z = 0.60
            plate.pose.orientation.z, plate.pose.orientation.w = sin(pose.yaw / 2), cos(pose.yaw / 2)
            markers.markers.append(plate)

            # Front normal ray arrow
            arrow = make_marker(5, Marker.ARROW, (0.04, 0.08, 0.14), ColorRGBA(r=0.20, g=0.75, b=1.0, a=0.95))
            arrow.points = [
                Point(x=pose.x, y=pose.y, z=0.60),
                Point(x=pose.x + 1.4 * s_yaw, y=pose.y - 1.4 * c_yaw, z=0.60),
            ]
            markers.markers.append(arrow)

            # 4 Insulator spheres
            for num, local_pt in enumerate(INSULATORS, 1):
                col = ins_by_tower.get((tid, num))
                rgba = color_rgba.get(col, ColorRGBA(r=0.75, g=0.75, b=0.75, a=0.65))
                sph = make_marker(6 + num, Marker.SPHERE, (0.12, 0.12, 0.16), rgba)
                sph.pose.position.x = pose.x + float(local_pt[0]) * c_yaw - float(local_pt[1]) * s_yaw
                sph.pose.position.y = pose.y + float(local_pt[0]) * s_yaw + float(local_pt[1]) * c_yaw
                sph.pose.position.z = float(local_pt[2])
                markers.markers.append(sph)

            # Text label
            txt = make_marker(15, Marker.TEXT_VIEW_FACING, (0.0, 0.0, 0.22), ColorRGBA(r=1.0, g=0.93, b=0.65, a=1.0))
            txt.pose.position.x, txt.pose.position.y, txt.pose.position.z = pose.x, pose.y, 1.85
            txt.text = f"{tid} ({pose.x:.2f}, {pose.y:.2f})"
            markers.markers.append(txt)

        self.markers_pub.publish(markers)

    def process(self):
        if not self.images or not self.intrinsics:
            return

        info_by_stamp = {stamp_ns(info.header.stamp): info for info in self.intrinsics}
        selected = None
        for image in reversed(self.images):
            key = stamp_ns(image.header.stamp)
            if key <= self.last_processed_ns:
                break
            info = info_by_stamp.get(key)
            if info is not None and info.header.frame_id == image.header.frame_id:
                selected = (image, info, key)
                break

        if selected is None:
            return

        image, info, key = selected
        if not self.aruco_poses:
            self.last_processed_ns = key
            bgr = self.bridge.imgmsg_to_cv2(image, "bgr8")
            cv2.rectangle(bgr, (0, 0), (bgr.shape[1], 26), (20, 14, 18), -1)
            cv2.putText(
                bgr, "Waiting for /aruco_tracker/pose (on ground / pre-takeoff)",
                (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (120, 220, 255), 1, cv2.LINE_AA,
            )
            debug_msg = self.bridge.cv2_to_imgmsg(bgr, "bgr8")
            debug_msg.header = image.header
            self.debug_pub.publish(debug_msg)
            now_s = self.get_clock().now().nanoseconds / 1e9
            if now_s - self._last_wait_log > 5.0:
                self._last_wait_log = now_s
                self.get_logger().info("[VISION] Ожидание позы /aruco_tracker/pose...")
            return

        aruco_pose = min(self.aruco_poses, key=lambda p: abs(stamp_ns(p.header.stamp) - key))
        if aruco_pose.header.frame_id not in ("map", "aruco_map"):
            return
        delta_ns = abs(stamp_ns(aruco_pose.header.stamp) - key)
        if delta_ns > self.sync_window_ns:
            return

        extrinsic = self._lookup_camera_extrinsic(image.header.frame_id, Time.from_msg(image.header.stamp))
        if extrinsic is None:
            return

        self.last_processed_ns = key
        bgr = self.bridge.imgmsg_to_cv2(image, "bgr8")
        k_mat = np.asarray(info.k, dtype=np.float64).reshape(3, 3)
        d_vec = np.asarray(info.d, dtype=np.float64)

        base = aruco_pose.pose
        attitude = quat_to_rot(base.orientation)
        cam_rot = attitude @ quat_to_rot(extrinsic.rotation)
        cam_pos = vec_xyz(base.position) + attitude @ vec_xyz(extrinsic.translation)

        newly_confirmed = self.tracker.observe(bgr, k_mat, d_vec, cam_rot, cam_pos)
        for tower_id in newly_confirmed:
            track = next((t for t in self.tracker.confirmed_tracks if t.tower_id == tower_id), None)
            if track is not None:
                pose = track.estimate_pose()
                if pose is not None:
                    self.get_logger().info(
                        f"[VISION] Обнаружена опора {tower_id}: aruco=({pose.x:.2f}, {pose.y:.2f}), "
                        f"yaw={pose.yaw:.2f} рад"
                    )

        debug_bgr = self.tracker.render_debug_image(
            bgr, k_mat, d_vec, cam_rot, cam_pos, sync_delta_ms=delta_ns / 1e6
        )
        debug_msg = self.bridge.cv2_to_imgmsg(debug_bgr, "bgr8")
        debug_msg.header = image.header
        self.debug_pub.publish(debug_msg)

        # Log and snapshot newly confirmed front/rear views.
        for track in self.tracker.confirmed_tracks:
            if not track.tower_id:
                continue
            for view_kind, flag in (
                ("front", len(track.view_colors("front")) == 4 and track.front_frames >= 3),
                ("rear", len(track.view_colors("rear")) == 4 and track.rear_frames >= 3),
            ):
                pair = (track.tower_id, view_kind)
                if flag and pair not in self._logged_confirmations:
                    self._logged_confirmations.add(pair)
                    colors = track.view_colors(view_kind)
                    pose = track.estimate_pose()
                    pos_str = f"({pose.x:.2f}, {pose.y:.2f})" if pose else "?"
                    self.get_logger().info(
                        f"[VISION] Подтверждён ракурс {view_kind} для {track.tower_id} {pos_str}: "
                        + ", ".join(f"{n}={colors[n]}" for n in sorted(colors))
                    )
                if (
                    self.save_artifacts
                    and pair not in self._saved_snapshots
                    and track.tower_id in self.tracker.last_view_labels
                    and self.tracker.last_view_labels[track.tower_id][0] == view_kind
                    and flag
                ):
                    self._saved_snapshots.add(pair)
                    cv2.imwrite(str(self.run_dir / f"{track.tower_id}_{view_kind}.jpg"), debug_bgr)

        self.publish_outputs()


def main():
    rclpy.init()
    node = TowerInspectorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
