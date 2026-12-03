"""ROS 2 web dashboard server (HTTP + SSE) with Baroque UI."""

from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from math import atan2
from pathlib import Path
import threading
from time import monotonic, sleep

from ament_index_python.packages import get_package_share_directory
import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as NavPath
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .world_parser import load_aruco_markers, load_wires_from_world


LATCHED_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def quat_yaw(q) -> float:
    return atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class WebServerNode(Node):
    """Serve Baroque mission UI and bridge ROS 2 topics/services to browser."""

    def __init__(self):
        super().__init__("web_server_node")

        self.declare_parameter("host", "0.0.0.0")
        self.declare_parameter("port", 8080)
        self.declare_parameter("aruco_yaml_path", "config/nto_aruco.yaml")
        self.declare_parameter("world_sdf_path", "worlds/nto_world.sdf")

        self.host = str(self.get_parameter("host").value)
        self.port = int(self.get_parameter("port").value)
        aruco_path = Path(str(self.get_parameter("aruco_yaml_path").value))
        world_path = Path(str(self.get_parameter("world_sdf_path").value))

        self.web_dir = Path(get_package_share_directory("nto_powerline_web")) / "web"
        self.map_config = {
            "markers": load_aruco_markers(aruco_path),
            "wires": load_wires_from_world(world_path),
        }
        self.get_logger().info(
            f"[WEB] Загружена карта: маркеров={len(self.map_config['markers'])}, "
            f"проводов={len(self.map_config['wires'])} из {world_path}"
        )

        self._lock = threading.Lock()
        self._shutdown_event = threading.Event()
        self._bridge = CvBridge()
        self._latest_debug_jpeg: bytes | None = None
        self._state = {
            "mission": {
                "status": "idle",
                "phase": "Ожидание подключения",
                "running": False,
                "towers_found": 0,
                "insulators_found": 0,
                "active_tower": None,
                "message": "Панель готова",
            },
            "insulators_payload": {"frame_id": "aruco_map", "insulators": [], "towers": []},
            "towers_detected": {"frame_id": "aruco_map", "towers": []},
            "drone_pose": None,
            "route": [],
        }

        self.create_subscription(String, "/insulators", self._on_insulators, LATCHED_QOS)
        self.create_subscription(String, "/nto/towers_detected", self._on_towers, LATCHED_QOS)
        self.create_subscription(String, "/nto/mission/state", self._on_mission_state, LATCHED_QOS)
        self.create_subscription(NavPath, "/nto/mission/route", self._on_route, LATCHED_QOS)
        self.create_subscription(
            PoseStamped, "/aruco_tracker/pose", self._on_drone_pose, qos_profile_sensor_data
        )
        self.create_subscription(
            Image, "/nto/vision/debug_image", self._on_debug_image, qos_profile_sensor_data
        )

        self._mission_clients = {
            "start": self.create_client(Trigger, "/nto/mission/start"),
            "stop": self.create_client(Trigger, "/nto/mission/stop"),
            "kill": self.create_client(Trigger, "/nto/mission/kill_switch"),
        }

        self._httpd = self._start_http_server()
        self.get_logger().info(
            f"[WEB] Барочный веб-интерфейс запущен: http://127.0.0.1:{self.port}/"
        )

    def _on_insulators(self, msg: String):
        try:
            data = json.loads(msg.data)
            with self._lock:
                self._state["insulators_payload"] = data
        except json.JSONDecodeError:
            pass

    def _on_towers(self, msg: String):
        try:
            data = json.loads(msg.data)
            with self._lock:
                self._state["towers_detected"] = data
        except json.JSONDecodeError:
            pass

    def _on_mission_state(self, msg: String):
        try:
            data = json.loads(msg.data)
            with self._lock:
                self._state["mission"] = data
        except json.JSONDecodeError:
            pass

    def _on_route(self, msg: NavPath):
        pts = [{"x": round(p.pose.position.x, 3), "y": round(p.pose.position.y, 3)} for p in msg.poses]
        with self._lock:
            self._state["route"] = pts

    def _on_drone_pose(self, msg: PoseStamped):
        p = msg.pose.position
        yaw = quat_yaw(msg.pose.orientation)
        with self._lock:
            self._state["drone_pose"] = {
                "x": round(float(p.x), 3),
                "y": round(float(p.y), 3),
                "z": round(float(p.z), 3),
                "yaw": round(float(yaw), 3),
            }

    def _on_debug_image(self, msg: Image):
        try:
            bgr = self._bridge.imgmsg_to_cv2(msg, "bgr8")
            ok, buf = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
            if ok:
                with self._lock:
                    self._latest_debug_jpeg = buf.tobytes()
        except Exception:
            pass

    def get_state_json(self) -> str:
        with self._lock:
            return json.dumps(self._state, ensure_ascii=False)

    def get_debug_jpeg(self) -> bytes | None:
        with self._lock:
            return self._latest_debug_jpeg

    def call_mission_service(self, action: str) -> tuple[bool, str]:
        client = self._mission_clients.get(action)
        if client is None:
            return False, f"Unknown action: {action}"
        if not client.wait_for_service(timeout_sec=1.5):
            return False, f"Сервис миссии ({action}) недоступен"
        self.get_logger().info(f"[WEB] Команда из веб-интерфейса: {action.upper()}")
        fut = client.call_async(Trigger.Request())
        deadline = monotonic() + 3.0
        while not fut.done() and monotonic() < deadline:
            sleep(0.05)
        if not fut.done() or fut.result() is None:
            return False, f"Таймаут ответа от сервиса {action}"
        res = fut.result()
        return bool(res.success), str(res.message)

    def _start_http_server(self) -> ThreadingHTTPServer:
        node = self

        class Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def log_message(self, format, *args):  # noqa: A002
                pass

            def _send(self, code: int, content_type: str, body: bytes):
                self.send_response(code)
                self.send_header("Content-Type", content_type)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):  # noqa: N802
                path = self.path.split("?", 1)[0]
                if path == "/":
                    self._send(HTTPStatus.OK, "text/html; charset=utf-8", (node.web_dir / "index.html").read_bytes())
                elif path == "/style.css":
                    self._send(HTTPStatus.OK, "text/css; charset=utf-8", (node.web_dir / "style.css").read_bytes())
                elif path == "/app.js":
                    self._send(HTTPStatus.OK, "application/javascript; charset=utf-8", (node.web_dir / "app.js").read_bytes())
                elif path in ("/baroque-fresco.webp", "/royal-damask.webp", "/gilded-frame.webp"):
                    self._send(HTTPStatus.OK, "image/webp", (node.web_dir / path[1:]).read_bytes())
                elif path == "/api/map_config":
                    body = json.dumps(node.map_config, ensure_ascii=False).encode("utf-8")
                    self._send(HTTPStatus.OK, "application/json; charset=utf-8", body)
                elif path == "/api/state":
                    self._send(HTTPStatus.OK, "application/json; charset=utf-8", node.get_state_json().encode("utf-8"))
                elif path == "/api/debug_image.jpg":
                    jpg = node.get_debug_jpeg()
                    if jpg is None:
                        self._send(HTTPStatus.NO_CONTENT, "text/plain", b"")
                    else:
                        self._send(HTTPStatus.OK, "image/jpeg", jpg)
                elif path == "/api/events":
                    self.send_response(HTTPStatus.OK)
                    self.send_header("Content-Type", "text/event-stream")
                    self.send_header("Cache-Control", "no-cache")
                    self.send_header("Connection", "keep-alive")
                    self.end_headers()
                    try:
                        while rclpy.ok() and not node._shutdown_event.is_set():
                            payload = f"data: {node.get_state_json()}\n\n".encode("utf-8")
                            self.wfile.write(payload)
                            self.wfile.flush()
                            node._shutdown_event.wait(0.25)
                    except (BrokenPipeError, ConnectionResetError):
                        pass
                else:
                    self._send(HTTPStatus.NOT_FOUND, "text/plain", b"Not Found")

            def do_POST(self):  # noqa: N802
                path = self.path.split("?", 1)[0]
                if path.startswith("/api/command/"):
                    action = path.rsplit("/", 1)[-1]
                    ok, msg = node.call_mission_service(action)
                    body = json.dumps({"success": ok, "message": msg}, ensure_ascii=False).encode("utf-8")
                    self._send(HTTPStatus.OK if ok else HTTPStatus.BAD_REQUEST, "application/json; charset=utf-8", body)
                else:
                    self._send(HTTPStatus.NOT_FOUND, "text/plain", b"Not Found")

        server = ThreadingHTTPServer((self.host, self.port), Handler)
        server.daemon_threads = True
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        return server

    def destroy_node(self):
        self._shutdown_event.set()
        if hasattr(self, "_httpd"):
            try:
                self._httpd.shutdown()
            except Exception:
                pass
            self._httpd.server_close()
        super().destroy_node()


def main():
    rclpy.init()
    node = WebServerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
