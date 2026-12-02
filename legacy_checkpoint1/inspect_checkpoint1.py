"""ROS 2 inspection node for the single-tower checkpoint."""

from collections import deque
from dataclasses import dataclass
import json

import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformException, TransformListener

from checkpoint1_debug import CheckpointDebug
from tower_vision import SCAN_VIEWS, TowerInspector, VisionTrace


VIEW_TOPIC = "/nto/checkpoint1/view"
OUTPUT_TOPIC = "/insulators"
FRONT = "/front_camera/camera"
DOWN = "/main_camera/camera"
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def stamp_key(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def position(vector):
    return np.array([vector.x, vector.y, vector.z])


def rotation(quaternion):
    x, y, z, w = quaternion.x, quaternion.y, quaternion.z, quaternion.w
    return np.array([
        [1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
        [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
        [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)],
    ])


def map_alias():
    # The stock Clover2 marker map publishes the aruco coordinate system as map.
    alias = TransformStamped()
    alias.header.frame_id = "map"
    alias.child_frame_id = "aruco_map"
    alias.transform.rotation.w = 1.0
    return alias


class InspectionFrames:
    """Match images, calibration and transforms for live or recorded input."""

    def __init__(self, buffer):
        self.inspector = TowerInspector()
        self.view = "idle"
        self.images = deque(maxlen=18)
        self.intrinsics = deque(maxlen=25)
        self.aruco_poses = deque(maxlen=30)
        self.last_stamp = -1
        self.wait_status = "Waiting for scan frame"
        self.converter = CvBridge()
        self.buffer = buffer

    def select_view(self, view):
        if view == "reset":
            self.inspector = TowerInspector()
            self.last_stamp = -1
            self.view = "idle"
        elif view in (*SCAN_VIEWS, "idle"):
            self.view = view
        else:
            return
        self.images.clear()
        self.wait_status = "Waiting for scan frame"

    def process_image(self, capture_debug=False):
        if not self.aruco_poses:
            self.wait_status = "Waiting for ArUco pose"
            return
        self.wait_status = "Waiting for next synchronized frame"
        calibration = {stamp_key(i.header.stamp): i for i in self.intrinsics}
        for image in reversed(self.images):
            key = stamp_key(image.header.stamp)
            if key <= self.last_stamp:
                break
            info = calibration.get(key)
            if info is None or info.header.frame_id != image.header.frame_id:
                self.wait_status = "Waiting for matching CameraInfo"
                continue
            stamp = Time.from_msg(image.header.stamp)
            aruco_pose = min(self.aruco_poses, key=lambda p: abs(stamp_key(p.header.stamp) - key))
            if aruco_pose.header.frame_id not in ("map", "aruco_map"):
                continue
            delta = abs(stamp_key(aruco_pose.header.stamp) - key)
            if delta > 90_000_000:
                self.wait_status = "ArUco pose outside 90 ms sync window"
                continue
            try:
                self.buffer.lookup_transform("aruco_map", image.header.frame_id, stamp)
                extrinsic = self.buffer.lookup_transform("base_link", image.header.frame_id, stamp).transform
            except TransformException:
                self.wait_status = "Waiting for camera TF at image timestamp"
                continue
            # Compose the camera mounting transform with the direct ArUco pose.
            # This avoids applying the MAVROS local-odometry offset to distant observations.
            base = aruco_pose.pose
            attitude = rotation(base.orientation)
            camera_rotation = attitude @ rotation(extrinsic.rotation)
            camera_position = position(base.position) + attitude @ position(extrinsic.translation)
            self.last_stamp = key
            bgr = self.converter.imgmsg_to_cv2(image, "bgr8")
            intrinsics = np.asarray(info.k).reshape(3, 3)
            trace = VisionTrace() if capture_debug else None
            self.inspector.observe(
                self.view, bgr, intrinsics, np.asarray(info.d),
                camera_rotation, camera_position, trace,
            )
            if trace is not None:
                return ProcessedFrame(image, bgr, intrinsics, camera_rotation, camera_position, delta / 1e6, trace)
            return


@dataclass
class ProcessedFrame:
    image: Image
    bgr: np.ndarray
    intrinsics: np.ndarray
    camera_rotation: np.ndarray
    camera_position: np.ndarray
    aruco_delta_ms: float
    trace: VisionTrace


class CheckpointInspector(Node):
    def __init__(self):
        super().__init__("nto_checkpoint1_inspector")
        buffer = Buffer(node=self)
        self.frames = InspectionFrames(buffer)
        self.listener = TransformListener(buffer, self)
        self.broadcaster = StaticTransformBroadcaster(self)
        self.broadcaster.sendTransform(map_alias())
        self.debug = CheckpointDebug(self, LATCHED, qos_profile_sensor_data)
        self.down_image = self.down_info = False
        self.last_payload = ""

        self.publisher = self.create_publisher(String, OUTPUT_TOPIC, LATCHED)
        self.create_subscription(String, VIEW_TOPIC, self.select_view, LATCHED)
        self.create_subscription(Image, FRONT + "/image_raw",
                                 lambda msg: self.frames.images.append(msg), qos_profile_sensor_data)
        self.create_subscription(CameraInfo, FRONT + "/camera_info",
                                 lambda msg: self.frames.intrinsics.append(msg), qos_profile_sensor_data)
        self.create_subscription(PoseStamped, "/aruco_tracker/pose",
                                 lambda msg: self.frames.aruco_poses.append(msg), qos_profile_sensor_data)
        self.create_subscription(Image, DOWN + "/image_raw", self.received_down_image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, DOWN + "/camera_info", self.received_down_info, qos_profile_sensor_data)
        self.create_timer(0.12, self.process)

    def received_down_image(self, _):
        self.down_image = True

    def received_down_info(self, _):
        self.down_info = True

    def select_view(self, message):
        self.frames.select_view(message.data)
        if message.data == "reset":
            self.debug.reset()
        self.last_payload = ""

    def process(self):
        sample = None
        if self.frames.view in SCAN_VIEWS:
            sample = self.frames.process_image(capture_debug=True)
        report = self.frames.inspector.report()
        report["view"] = self.frames.view
        report["cameras_ready"] = bool(
            self.frames.images and self.frames.intrinsics and self.down_image and self.down_info
        )
        payload = json.dumps(report, ensure_ascii=False)
        if payload != self.last_payload:
            self.publisher.publish(String(data=payload))
            self.last_payload = payload

        latest = self.frames.images[-1] if self.frames.images else None
        tracking = None
        if latest is not None and self.frames.aruco_poses:
            aruco = self.frames.aruco_poses[-1]
            stamp = stamp_key(aruco.header.stamp)
            if aruco.header.frame_id in ("map", "aruco_map") and abs(stamp_key(latest.header.stamp) - stamp) < 500_000_000:
                tracking = (stamp / 1e9, position(aruco.pose.position), rotation(aruco.pose.orientation)[:, 0])
        self.debug.publish(self.frames.converter, latest, sample, report, self.frames.inspector.pose,
                           tracking, self.frames.wait_status, len(self.frames.inspector.poses))


def main():
    rclpy.init()
    node = CheckpointInspector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
