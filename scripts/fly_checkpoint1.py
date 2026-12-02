"""Fly the fixed single-tower checkpoint in NTO World."""

import json
from math import cos, pi, sin
import signal
from statistics import median
from time import monotonic, sleep

import rclpy
from clover2 import Clover2
from clover2_pose_msgs.srv import GetMap
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import ExtendedState
from nav_msgs.msg import Path
from std_msgs.msg import String

from checkpoint1_debug import FRAME, PHASE_TOPIC, ROUTE_TOPIC
from inspect_checkpoint1 import LATCHED, OUTPUT_TOPIC, VIEW_TOPIC


ALTITUDE = 1.45
MIN_SCAN_TIME = 2.0
# Survey waypoints in aruco_map, independent of the vision inputs.
# Each tuple is view, X, Y, and camera heading in radians.
ROUTE = (
    ("front", 5.75, 8.42, -1.13),
    ("angle", 4.60, 7.25, -0.31),
    ("transit", 4.78, 5.75, 0.44),
    ("rear", 7.45, 4.78, 2.01),
)


def wait_for(condition, timeout, message):
    deadline = monotonic() + timeout
    while rclpy.ok() and monotonic() < deadline:
        if result := condition():
            return result
        sleep(0.10)
    raise RuntimeError(message)


class CheckpointFlight:
    def __init__(self):
        self.drone = Clover2("nto_checkpoint1_flight")
        self.view = self.drone.create_publisher(String, VIEW_TOPIC, LATCHED)
        self.phase = self.drone.create_publisher(String, PHASE_TOPIC, LATCHED)
        self.route = self.drone.create_publisher(Path, ROUTE_TOPIC, LATCHED)
        self.report = {}
        self.landed = None
        self.poses = []
        self.drone.create_subscription(String, OUTPUT_TOPIC, self.on_report, LATCHED)
        self.drone.create_subscription(ExtendedState, "/mavros/extended_state", self.on_extended_state, 10)
        self.drone.create_subscription(PoseStamped, "/aruco_tracker/pose", self.on_aruco_pose, 10)

    def on_report(self, message):
        self.report = json.loads(message.data)

    def on_extended_state(self, message):
        self.landed = message.landed_state

    def on_aruco_pose(self, message):
        self.poses.append(message.pose.position)
        if len(self.poses) > 15:
            del self.poses[0]

    def verify_map(self):
        client = self.drone.create_client(GetMap, "/map_server/get_map")
        if not client.wait_for_service(timeout_sec=3):
            raise RuntimeError("Сервер карты ArUco не отвечает")
        response = client.call_async(GetMap.Request())
        result = wait_for(lambda: response.done() and response.result(), 4, "Не получена карта ArUco")
        if self.drone.get_node_names_and_namespaces().count(("map_server", "/")) != 1:
            raise RuntimeError("Для полёта должен работать один map_server")
        if {marker.id for marker in result.map.markers} != set(range(196)):
            raise RuntimeError("Для этого маршрута требуется карта NTO World с ID 0–195")

    def navigate(self, frame, timeout, **target):
        task = self.drone.navigate(frame, **target)
        try:
            task.wait(timeout)
        except BaseException:
            task.cancel()
            raise

    def set_phase(self, phase):
        self.phase.publish(String(data=phase))

    def publish_route(self, start):
        path = Path()
        path.header.frame_id = FRAME
        path.header.stamp = self.drone.get_clock().now().to_msg()
        for _, x, y, yaw in (("start", *start, pi), *ROUTE, ("return", *start, pi)):
            goal = PoseStamped(header=path.header)
            goal.pose.position.x, goal.pose.position.y, goal.pose.position.z = x, y, ALTITUDE
            goal.pose.orientation.z, goal.pose.orientation.w = sin(yaw / 2), cos(yaw / 2)
            path.poses.append(goal)
        self.route.publish(path)

    def survey(self):
        self.set_phase("Preflight")
        self.verify_map()
        self.view.publish(String(data="reset"))
        wait_for(lambda: self.report.get("cameras_ready"), 12, "Нет кадров и CameraInfo обеих камер")
        wait_for(lambda: self.landed == ExtendedState.LANDED_STATE_ON_GROUND, 6, "Дрон должен быть на земле")
        if self.drone.is_armed():
            raise RuntimeError("Перед взлётом дрон должен быть разоружён")

        complete = None
        try:
            self.set_phase("Takeoff")
            print("Взлёт", flush=True)
            self.navigate("base_link", 27, z=ALTITUDE, speed=0.45)
            wait_for(lambda: len(self.poses) >= 8, 7, "Нет устойчивой позы ArUco над стартом")
            samples = tuple(self.poses)
            start = (median(p.x for p in samples), median(p.y for p in samples))
            self.publish_route(start)
            for view, x, y, yaw in ROUTE:
                self.set_phase("Moving around tower" if view == "transit" else f"Flying to {view} view")
                print(f"Точка {view}, ({x:.2f}, {y:.2f})", flush=True)
                self.navigate("aruco_map", 33, x=x, y=y, z=ALTITUDE, yaw=yaw, speed=0.75)
                if view != "transit":
                    self.set_phase(f"Scanning {view} view")
                    self.view.publish(String(data=view))
                    scan_end = monotonic() + MIN_SCAN_TIME
                    if view == "rear":
                        complete = wait_for(
                            lambda: self.report if monotonic() >= scan_end
                            and self.report.get("rear_confirmed") else None,
                            10, "Задний ракурс не подтвердил четыре номера и цвета",
                        )
                    else:
                        wait_for(
                            lambda: monotonic() >= scan_end
                            and len(self.report.get("views", {}).get(view, {})) == 4,
                            9, f"С ракурса {view} не получены четыре цвета",
                        )
                    self.view.publish(String(data="idle"))

            self.set_phase("Returning to takeoff point")
            print(f"Возврат к старту {start}", flush=True)
            self.navigate("aruco_map", 35, x=start[0], y=start[1], z=ALTITUDE, yaw=pi, speed=0.75)
        finally:
            self.view.publish(String(data="idle"))
            if self.landed != ExtendedState.LANDED_STATE_ON_GROUND or self.drone.is_armed():
                self.set_phase("Landing")
                if not self.drone.land():
                    raise RuntimeError("Clover2 не подтвердил команду посадки")
                wait_for(
                    lambda: self.landed == ExtendedState.LANDED_STATE_ON_GROUND and not self.drone.is_armed(),
                    22, "Посадка и дизарм не подтверждены",
                )

        self.set_phase("Landed and disarmed")
        print("Посадка подтверждена", flush=True)
        print(json.dumps(complete, ensure_ascii=False, indent=2), flush=True)


def main():
    flight = CheckpointFlight()

    def stop(_signum, _frame):
        raise KeyboardInterrupt

    # Keep ROS services available for the landing request during an interruption.
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    try:
        flight.survey()
    except KeyboardInterrupt:
        flight.set_phase("Interrupted")
        raise SystemExit(130) from None
    except Exception:
        flight.set_phase("Aborted")
        raise


if __name__ == "__main__":
    main()
