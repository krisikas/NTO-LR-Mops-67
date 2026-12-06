"""Autonomous flight mission manager with Start / Stop / Kill Switch services."""

from datetime import datetime
import json
from math import atan2, dist, nan, pi
from pathlib import Path
from statistics import median
import threading
from time import monotonic, sleep

from clover2 import Clover2
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import ExtendedState
from mavros_msgs.srv import CommandBool, CommandLong
from nav_msgs.msg import Path as NavPath
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .planner import (
    Waypoint,
    build_next_tower_search_waypoints,
    build_outer_square_waypoints,
    build_perimeter_approach_waypoints,
    build_tower_inspection_points,
    build_tower_side_pass,
    order_towers_along_line,
    pick_boundary_lead_tower,
)


LATCHED_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class MissionAborted(Exception):
    """Raised when stop or kill switch interrupts active flight."""


class MissionManager:
    """Manage autonomous power line survey via Clover2 and ROS 2 services."""

    def __init__(self):
        self.drone = Clover2("mission_manager_node")
        self.log = self.drone.get_logger()

        self.drone.declare_parameter("target_towers_count", 3)
        self.drone.declare_parameter("z_safe", 2.50)
        self.drone.declare_parameter("z_scan", 1.25)
        self.drone.declare_parameter("first_tower_z_inspect", 1.15)
        self.drone.declare_parameter("z_inspect", 0.85)
        self.drone.declare_parameter("flight_speed", 0.70)
        self.drone.declare_parameter("first_tower_standoff_m", 1.15)
        self.drone.declare_parameter("standoff_m", 1.15)
        self.drone.declare_parameter("inspect_hold_s", 4.5)
        self.drone.declare_parameter("auto_start", False)
        self.drone.declare_parameter("save_mission_log", True)
        self.drone.declare_parameter("debug_output_dir", "debug_runs")

        self.target_towers = int(self.drone.get_parameter("target_towers_count").value)
        self.z_safe = float(self.drone.get_parameter("z_safe").value)
        self.z_scan = float(self.drone.get_parameter("z_scan").value)
        self.first_tower_z_inspect = float(self.drone.get_parameter("first_tower_z_inspect").value)
        self.z_inspect = float(self.drone.get_parameter("z_inspect").value)
        self.speed = float(self.drone.get_parameter("flight_speed").value)
        self.first_tower_standoff_m = float(self.drone.get_parameter("first_tower_standoff_m").value)
        self.standoff_m = float(self.drone.get_parameter("standoff_m").value)
        self.inspect_hold_s = float(self.drone.get_parameter("inspect_hold_s").value)
        self.auto_start = bool(self.drone.get_parameter("auto_start").value)
        self.save_mission_log = bool(self.drone.get_parameter("save_mission_log").value)
        self.debug_dir = Path(str(self.drone.get_parameter("debug_output_dir").value))

        # Initialize locks and state before creating ROS subscriptions/services,
        # because Clover2 already spins its executor in a background thread.
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._kill_event = threading.Event()
        self._active_task = None
        self._worker: threading.Thread | None = None

        self._towers: list[dict] = []
        self._insulators_report: dict = {}
        self._aruco_poses: list = []
        self._landed_state: int | None = None
        self._planned_route: list[Waypoint] = []
        self._flight_start_monotonic: float | None = None
        self._flight_elapsed_s: float = 0.0
        self._start_locked: bool = False
        self._status = {
            "status": "idle",
            "phase": "Ожидание команды Старт",
            "running": False,
            "can_start": True,
            "elapsed_s": 0.0,
            "towers_found": 0,
            "insulators_found": 0,
            "active_tower": None,
            "message": "Система готова к обследованию",
        }

        self.state_pub = self.drone.create_publisher(String, "/nto/mission/state", LATCHED_QOS)
        self.status_text_pub = self.drone.create_publisher(String, "/nto/mission/status_text", LATCHED_QOS)
        self.inspect_target_pub = self.drone.create_publisher(String, "/nto/vision/inspect_target", LATCHED_QOS)
        self.route_pub = self.drone.create_publisher(NavPath, "/nto/mission/route", LATCHED_QOS)

        self.drone.create_subscription(
            String, "/nto/towers_detected", self._on_towers, LATCHED_QOS
        )
        self.drone.create_subscription(
            String, "/insulators", self._on_insulators, LATCHED_QOS
        )
        self.drone.create_subscription(
            PoseStamped, "/aruco_tracker/pose", self._on_aruco_pose, qos_profile_sensor_data
        )
        self.drone.create_subscription(
            ExtendedState, "/mavros/extended_state", self._on_extended_state, 10
        )

        self.vision_reset_client = self.drone.create_client(Trigger, "/nto/vision/reset")
        self.arming_client = self.drone.create_client(CommandBool, "/mavros/cmd/arming")
        self.cmd_long_client = self.drone.create_client(CommandLong, "/mavros/cmd/command")

        self.drone.create_service(Trigger, "/nto/mission/start", self._srv_start)
        self.drone.create_service(Trigger, "/nto/mission/stop", self._srv_stop)
        self.drone.create_service(Trigger, "/nto/mission/kill_switch", self._srv_kill)
        self.drone.create_timer(0.5, self._on_timer_tick)

        self._publish_state()
        self.log.info("[MISSION] Менеджер миссии запущен. Ожидание команды /nto/mission/start.")

        if self.auto_start:
            self.log.info("[MISSION] auto_start=true -> автоматический запуск миссии через 2 сек.")
            threading.Timer(2.0, self._trigger_start_internal).start()

    def _on_towers(self, msg: String):
        try:
            data = json.loads(msg.data)
            with self._lock:
                self._towers = data.get("towers", [])
                self._status["towers_found"] = len(self._towers)
        except json.JSONDecodeError:
            pass

    def _on_insulators(self, msg: String):
        try:
            data = json.loads(msg.data)
            with self._lock:
                self._insulators_report = data
                self._status["insulators_found"] = len(data.get("insulators", []))
        except json.JSONDecodeError:
            pass

    def _on_aruco_pose(self, msg: PoseStamped):
        with self._lock:
            self._aruco_poses.append(msg.pose.position)
            if len(self._aruco_poses) > 20:
                del self._aruco_poses[0]

    def _on_extended_state(self, msg: ExtendedState):
        with self._lock:
            self._landed_state = msg.landed_state

    def _on_timer_tick(self):
        with self._lock:
            is_running = bool(self._status["running"])
        if is_running:
            self._publish_state()

    def _set_state(self, status: str, phase: str, running: bool, message: str, active_tower=None):
        with self._lock:
            if running and self._flight_start_monotonic is None:
                self._flight_start_monotonic = monotonic()
                self._flight_elapsed_s = 0.0
            elif not running and self._flight_start_monotonic is not None:
                self._flight_elapsed_s = monotonic() - self._flight_start_monotonic
                self._flight_start_monotonic = None
            self._status.update({
                "status": status,
                "phase": phase,
                "running": running,
                "can_start": (not running) and (not self._start_locked),
                "active_tower": active_tower,
                "towers_found": len(self._towers),
                "insulators_found": len(self._insulators_report.get("insulators", [])),
                "message": message,
            })
        self.log.info(f"[MISSION] [{status.upper()}] {phase}: {message}")
        self._publish_state()

    def _publish_state(self):
        with self._lock:
            if self._flight_start_monotonic is not None and self._status["running"]:
                self._status["elapsed_s"] = round(monotonic() - self._flight_start_monotonic, 1)
            else:
                self._status["elapsed_s"] = round(self._flight_elapsed_s, 1)
            payload = json.dumps(
                {**self._status, "controls_locked": self._start_locked}, ensure_ascii=False
            )
            text = f"[{self._status['status'].upper()}] {self._status['phase']} — {self._status['message']}"
        self.state_pub.publish(String(data=payload))
        self.status_text_pub.publish(String(data=text))

    def _publish_route(self):
        path = NavPath()
        path.header.frame_id = "aruco_map"
        path.header.stamp = self.drone.get_clock().now().to_msg()
        for item in self._planned_route:
            ps = PoseStamped(header=path.header)
            ps.pose.position.x = item.x
            ps.pose.position.y = item.y
            ps.pose.position.z = item.z
            path.poses.append(ps)
        self.route_pub.publish(path)

    def _trigger_start_internal(self):
        with self._lock:
            if self._start_locked:
                return False, "Старт заблокирован после Стоп / Kill Switch"
            if self._status["running"]:
                return False, "Миссия уже выполняется"
            self._stop_event.clear()
            self._kill_event.clear()
            self._planned_route.clear()
            self._towers.clear()
            self._insulators_report.clear()
            self._flight_start_monotonic = monotonic()
            self._flight_elapsed_s = 0.0
            self._status["running"] = True
            self._status["can_start"] = False
            self._status["towers_found"] = 0
            self._status["insulators_found"] = 0
        self._publish_route()
        self._publish_state()
        self._worker = threading.Thread(target=self._run_mission_thread, daemon=True)
        self._worker.start()
        return True, "Миссия запущена"

    def _srv_start(self, _req, res):
        ok, msg = self._trigger_start_internal()
        res.success = ok
        res.message = msg
        return res

    def _srv_stop(self, _req, res):
        self.log.warning("[MISSION] Получена команда СТОП! Прерывание обследования и посадка.")
        with self._lock:
            self._start_locked = True
            self._status["can_start"] = False
        self._stop_event.set()
        self._publish_state()
        self._cancel_active_task()
        if not self._status["running"]:
            threading.Thread(target=self._safe_land_only, daemon=True).start()
        res.success = True
        res.message = "Stopping mission and landing"
        return res

    def _srv_kill(self, _req, res):
        self.log.error("[MISSION] Получена команда KILL SWITCH! Экстренный дизарм дрона!")
        with self._lock:
            self._start_locked = True
            self._status["can_start"] = False
        self._kill_event.set()
        self._stop_event.set()
        self._publish_state()
        self._cancel_active_task()
        self._force_disarm()
        self._set_state("killed", "Kill Switch", False, "Экстренное прерывание и дизарм выполнены")
        res.success = True
        res.message = "Kill switch triggered and disarm sent"
        return res

    def _cancel_active_task(self):
        with self._lock:
            task = self._active_task
        if task is not None:
            try:
                task.cancel()
            except Exception:
                pass

    def _force_disarm(self):
        if self.cmd_long_client.service_is_ready():
            req = CommandLong.Request()
            req.command = 400  # MAV_CMD_COMPONENT_ARM_DISARM
            req.param1 = 0.0
            req.param2 = 21196.0  # Force disarm in flight
            self.cmd_long_client.call_async(req)
        if self.arming_client.service_is_ready():
            req = CommandBool.Request()
            req.value = False
            self.arming_client.call_async(req)
        if hasattr(self.drone, "disarm"):
            try:
                self.drone.disarm()
            except Exception:
                pass

    def _check_abort(self):
        if self._kill_event.is_set():
            raise MissionAborted("Kill switch activated")
        if self._stop_event.is_set():
            raise MissionAborted("Stop requested")

    def _wait_condition(self, predicate, timeout: float, error_msg: str):
        deadline = monotonic() + timeout
        while rclpy.ok() and monotonic() < deadline:
            self._check_abort()
            val = predicate()
            if val:
                return val
            sleep(0.1)
        raise RuntimeError(error_msg)

    def _navigate(self, frame: str, timeout: float = 35.0, **kwargs):
        self._check_abort()
        if frame == "aruco_map" and "x" in kwargs and "y" in kwargs:
            self._planned_route.append(
                Waypoint(float(kwargs["x"]), float(kwargs["y"]), float(kwargs["z"]), float(kwargs.get("yaw", 0.0)))
            )
            self._publish_route()
        last_exc = None
        for attempt in range(2):
            task = self.drone.navigate(frame, **kwargs)
            with self._lock:
                self._active_task = task
            try:
                deadline = monotonic() + timeout
                while rclpy.ok() and monotonic() < deadline:
                    self._check_abort()
                    if hasattr(task, "done") and task.done():
                        task.wait(0.1)
                        return
                    try:
                        task.wait(0.15)
                        return
                    except TimeoutError:
                        continue
                    except Exception as exc:
                        if "timeout" in str(exc).lower():
                            continue
                        raise
                raise RuntimeError(f"Таймаут навигации к {kwargs}")
            except MissionAborted:
                try:
                    task.cancel()
                except Exception:
                    pass
                raise
            except Exception as exc:
                last_exc = exc
                try:
                    task.cancel()
                except Exception:
                    pass
                if attempt == 0 and "offboard" in str(exc).lower():
                    self.log.warning(f"[MISSION] Временная ошибка offboard ({exc}), повтор через 0.6с...")
                    sleep(0.6)
                    continue
                raise
            finally:
                with self._lock:
                    self._active_task = None
        if last_exc is not None:
            raise last_exc

    def _safe_land_only(self):
        try:
            self._set_state("stopping", "Экстренная посадка", True, "Выполнение посадки по команде Стоп")
            self.drone.land()
            deadline = monotonic() + 25.0
            while rclpy.ok() and monotonic() < deadline and not self._kill_event.is_set():
                with self._lock:
                    landed = self._landed_state == ExtendedState.LANDED_STATE_ON_GROUND
                if landed and not self.drone.is_armed():
                    break
                sleep(0.2)
            if not self._kill_event.is_set():
                self._set_state("landed", "Остановлено", False, "Дрон совершил посадку по команде Стоп")
        except Exception as exc:
            self._set_state("error", "Ошибка посадки", False, str(exc))

    def _get_towers_snapshot(self) -> list[dict]:
        with self._lock:
            return [dict(t) for t in self._towers]

    def _current_aruco_z(self) -> float | None:
        with self._lock:
            recent = list(self._aruco_poses[-5:])
        if not recent:
            return None
        return float(median(p.z for p in recent))

    def _fly_safe_to(self, x: float, y: float, yaw: float = nan):
        self._navigate("aruco_map", timeout=35.0, x=x, y=y, z=self.z_safe, yaw=yaw, speed=self.speed)

    def _ensure_safe_altitude(self, x: float, y: float, yaw: float = nan):
        """Climb vertically to z_safe and verify height before horizontal transit."""
        cur_z = self._current_aruco_z()
        if cur_z is not None and cur_z >= self.z_safe - 0.22:
            return
        self._navigate("aruco_map", timeout=25.0, x=x, y=y, z=self.z_safe, yaw=yaw, speed=0.45)
        deadline = monotonic() + 4.0
        while rclpy.ok() and monotonic() < deadline:
            self._check_abort()
            cur_z = self._current_aruco_z()
            if cur_z is not None and cur_z >= self.z_safe - 0.22:
                return
            sleep(0.15)

    def _fly_safe_transit(
        self, from_xy: tuple[float, float], to_xy: tuple[float, float],
        final_yaw: float, *, around: dict | None = None,
    ):
        """Hold heading at z_safe until reaching the destination."""
        self._ensure_safe_altitude(*from_xy)
        side_points = build_tower_side_pass(from_xy, to_xy, around) if around else ()
        current_xy = from_xy
        for point in (*side_points, to_xy):
            if dist(current_xy, point) <= 0.15:
                continue
            self._fly_safe_to(*point)
            current_xy = point
        self._fly_safe_to(*to_xy, final_yaw)

    def _run_mission_thread(self):
        try:
            self.inspect_target_pub.publish(String(data=""))
            self._set_state("preflight", "Предполётная проверка", True, "Сброс трекера и проверка ArUco")
            if not self.vision_reset_client.wait_for_service(timeout_sec=2.0):
                raise RuntimeError("Нода распознавания недоступна для сброса")
            reset = self.vision_reset_client.call_async(Trigger.Request())
            self._wait_condition(reset.done, 3.0, "Истёк таймаут сброса распознавания")
            response = reset.result()
            if response is None or not response.success:
                raise RuntimeError("Нода распознавания не подтвердила сброс")

            self._wait_condition(
                lambda: self._landed_state == ExtendedState.LANDED_STATE_ON_GROUND,
                10.0,
                "Дрон не находится на земле перед стартом",
            )

            self._set_state("takeoff", "Взлёт", True, f"Взлёт на безопасную высоту {self.z_safe:.2f} м")
            with self._lock:
                self._aruco_poses.clear()
            self._navigate("base_link", timeout=28.0, z=self.z_safe, speed=0.45)

            self._wait_condition(
                lambda: len(self._aruco_poses) >= 6,
                8.0,
                "Нет устойчивой позы /aruco_tracker/pose после взлёта",
            )
            with self._lock:
                samples = list(self._aruco_poses)
            start_xy = (
                float(median(p.x for p in samples)),
                float(median(p.y for p in samples)),
            )
            self.log.info(f"[MISSION] Точка старта зафиксирована: ({start_xy[0]:.2f}, {start_xy[1]:.2f})")

            # Phase 1: Fly the ENTIRE outer square cleanly at z_scan without stopping in center.
            square_wps = build_outer_square_waypoints(self.z_scan)
            last_xy = start_xy
            self._set_state("searching", "Идёт поиск по квадрату", True, "Облёт всего внешнего квадрата для поиска опор")
            for idx, wp in enumerate(square_wps, 1):
                self._set_state(
                    "searching",
                    f"Идёт поиск по квадрату ({idx}/{len(square_wps)})",
                    True,
                    f"Точка {wp.label}: ({wp.x:.2f}, {wp.y:.2f})",
                )
                if idx > 1 and wp.yaw != square_wps[idx - 2].yaw:
                    self._navigate(
                        "aruco_map", timeout=15.0,
                        x=last_xy[0], y=last_xy[1], z=wp.z, yaw=wp.yaw, speed=self.speed,
                    )
                self._navigate(
                    "aruco_map", timeout=35.0, x=wp.x, y=wp.y, z=wp.z, yaw=wp.yaw, speed=self.speed
                )
                last_xy = (wp.x, wp.y)

            towers = self._get_towers_snapshot()
            if not towers:
                raise RuntimeError("После полного пролёта квадрата не обнаружено ни одной опоры")

            # Pick the tower whose blue-plate normal ray hits the boundary first.
            lead_tower, ray_dist = pick_boundary_lead_tower(towers)
            self._set_state(
                "searching",
                f"Выбрана опора {lead_tower['tower_id']}",
                True,
                f"Ближайшая к границе по лучу таблички: {lead_tower['tower_id']} (луч {ray_dist:.2f} м)",
            )

            # Phase 2: Inspect lead tower first, then inspect/search remaining towers in sequence.
            inspected_ids: set[str] = set()
            last_inspected_tower = None
            departure_tower = None
            tried_search_spots: list[tuple[float, float]] = []
            ordinals = {1: "первой", 2: "второй", 3: "третьей"}

            while True:
                self._check_abort()
                towers = self._get_towers_snapshot()
                uninspected = [t for t in towers if t["tower_id"] not in inspected_ids]

                if not inspected_ids:
                    tower = next((t for t in uninspected if t["tower_id"] == lead_tower["tower_id"]), None)
                    if tower is None and uninspected:
                        tower = uninspected[0]
                elif uninspected:
                    tower = order_towers_along_line(uninspected, last_xy)[0]
                else:
                    tower = None

                if tower is not None:
                    tid = tower["tower_id"]
                    order_idx = len(inspected_ids) + 1
                    ord_word = ordinals.get(order_idx, f"{order_idx}-й")
                    inspected_ids.add(tid)

                    # Pause recording while flying at z_safe and aligning horizontally first.
                    self.inspect_target_pub.publish(String(data=""))

                    # For the 1st (boundary lead) tower: fly at z_safe along outer perimeter to approx front,
                    # back off at z_safe toward empty boundary, refine pose, then move to scan point.
                    tower_standoff = self.first_tower_standoff_m if order_idx == 1 else self.standoff_m
                    inspect_z = self.first_tower_z_inspect if order_idx == 1 else self.z_inspect
                    previous_xy = (
                        (last_inspected_tower["x"], last_inspected_tower["y"])
                        if last_inspected_tower is not None else None
                    )

                    if order_idx == 1:
                        approx_wp, _ = build_tower_inspection_points(
                            tower, standoff_m=tower_standoff, z_inspect=self.z_safe
                        )
                        approach_wps = build_perimeter_approach_waypoints(
                            last_xy, (approx_wp.x, approx_wp.y), self.z_safe
                        )
                        self._set_state(
                            "inspecting",
                            f"Летит к {ord_word} опоре ({tid}) на высоте {self.z_safe:.2f}м",
                            True,
                            f"Обход по периметру на {self.z_safe:.2f}м к {tid} ({tower['x']:.2f}, {tower['y']:.2f}) без снижения",
                            active_tower=tid,
                        )
                        self._ensure_safe_altitude(*last_xy)
                        for wp in approach_wps:
                            self._fly_safe_to(wp.x, wp.y)
                            last_xy = (wp.x, wp.y)
                        tower_yaw = atan2(tower["y"] - last_xy[1], tower["x"] - last_xy[0])
                        self._fly_safe_to(*last_xy, tower_yaw)
                        self._fly_safe_to(approx_wp.x, approx_wp.y)
                        last_xy = (approx_wp.x, approx_wp.y)
                        sleep(0.3)

                        refined = next((t for t in self._get_towers_snapshot() if t["tower_id"] == tid), tower)
                        backoff_standoff = max(self.first_tower_standoff_m, 2.05)
                        backoff_wp, _ = build_tower_inspection_points(
                            refined, standoff_m=backoff_standoff, z_inspect=1.55
                        )
                        self._set_state(
                            "inspecting",
                            f"Отлёт назад от {tid} для уточнения",
                            True,
                            f"Отход на {backoff_standoff:.2f}м к границе на {self.z_safe:.2f}м и уточнение позы",
                            active_tower=tid,
                        )
                        self._fly_safe_to(backoff_wp.x, backoff_wp.y, backoff_wp.yaw)
                        last_xy = (backoff_wp.x, backoff_wp.y)
                        self._navigate(
                            "aruco_map", timeout=20.0,
                            x=backoff_wp.x, y=backoff_wp.y, z=backoff_wp.z, yaw=backoff_wp.yaw, speed=0.45,
                        )
                        sleep(1.2)

                        refined = next((t for t in self._get_towers_snapshot() if t["tower_id"] == tid), refined)
                        aligned_wp, _ = build_tower_inspection_points(
                            refined, standoff_m=tower_standoff, z_inspect=inspect_z
                        )
                        self._set_state(
                            "inspecting",
                            f"Перемещение на сканирование {tid}",
                            True,
                            f"Уточнённая точка сканирования: {tower_standoff:.2f}м, z={inspect_z:.2f}м",
                            active_tower=tid,
                        )
                        self._navigate(
                            "aruco_map", timeout=20.0,
                            x=aligned_wp.x, y=aligned_wp.y, z=aligned_wp.z, yaw=aligned_wp.yaw, speed=0.45,
                        )
                        last_xy = (aligned_wp.x, aligned_wp.y)
                        sleep(0.5)
                    else:
                        init_front_wp, _ = build_tower_inspection_points(
                            tower, standoff_m=tower_standoff, z_inspect=inspect_z, avoid_xy=previous_xy
                        )
                        self._set_state(
                            "inspecting",
                            f"Летит к {ord_word} опоре ({tid}) на высоте {self.z_safe:.2f}м",
                            True,
                            f"Подлёт на дистанцию {tower_standoff:.2f}м к {tid} ({tower['x']:.2f}, {tower['y']:.2f}) без снижения",
                            active_tower=tid,
                        )
                        self._fly_safe_transit(
                            last_xy, (init_front_wp.x, init_front_wp.y), init_front_wp.yaw,
                            around=departure_tower,
                        )
                        last_xy = (init_front_wp.x, init_front_wp.y)
                        sleep(0.4)

                        # Re-read refined tower pose updated during transit and align horizontally at z_safe.
                        refined = next((t for t in self._get_towers_snapshot() if t["tower_id"] == tid), tower)
                        aligned_wp, _ = build_tower_inspection_points(
                            refined, standoff_m=tower_standoff, z_inspect=inspect_z, avoid_xy=previous_xy
                        )
                        if dist(last_xy, (aligned_wp.x, aligned_wp.y)) > 0.08 or abs(aligned_wp.yaw - init_front_wp.yaw) > 0.05:
                            self._set_state(
                                "inspecting",
                                f"Выравнивание над точкой перед {tid}",
                                True,
                                f"Коррекция позиции на {self.z_safe:.2f}м до ({aligned_wp.x:.2f}, {aligned_wp.y:.2f})",
                                active_tower=tid,
                            )
                            self._fly_safe_to(aligned_wp.x, aligned_wp.y, aligned_wp.yaw)
                            last_xy = (aligned_wp.x, aligned_wp.y)

                        # Descend ONLY after horizontal alignment at safe distance.
                        self._set_state(
                            "inspecting",
                            f"Снижение перед {ord_word} опорой ({tid})",
                            True,
                            f"Снижение на {inspect_z:.2f}м на дистанции {tower_standoff:.2f}м",
                            active_tower=tid,
                        )
                        self._navigate(
                            "aruco_map", timeout=20.0,
                            x=aligned_wp.x, y=aligned_wp.y, z=aligned_wp.z, yaw=aligned_wp.yaw, speed=0.45,
                        )
                        sleep(0.6)

                    # Fine close-up alignment check before turning on insulator recording.
                    refined2 = next((t for t in self._get_towers_snapshot() if t["tower_id"] == tid), refined)
                    last_inspected_tower = refined2
                    if order_idx == 1:
                        final_wp, _ = build_tower_inspection_points(
                            refined2, standoff_m=tower_standoff, z_inspect=inspect_z
                        )
                    else:
                        # The scan point already clears the previous tower. Only turn after descent.
                        yaw = atan2(refined2["y"] - last_xy[1], refined2["x"] - last_xy[0])
                        final_wp = Waypoint(*last_xy, inspect_z, yaw)
                    if dist(last_xy, (final_wp.x, final_wp.y)) > 0.08 or abs(final_wp.yaw - aligned_wp.yaw) > 0.05:
                        self._navigate(
                            "aruco_map", timeout=15.0,
                            x=final_wp.x, y=final_wp.y, z=final_wp.z, yaw=final_wp.yaw, speed=0.35,
                        )
                        last_xy = (final_wp.x, final_wp.y)

                    self._set_state(
                        "inspecting",
                        f"Запись изоляторов {ord_word} опоры ({tid})",
                        True,
                        f"Поза {tid} выровнена ({refined2['x']:.2f}, {refined2['y']:.2f}), запись изоляторов",
                        active_tower=tid,
                    )
                    self.inspect_target_pub.publish(String(data=tid))
                    hold_end = monotonic() + self.inspect_hold_s
                    while monotonic() < hold_end:
                        self._check_abort()
                        cur = next((t for t in self._get_towers_snapshot() if t["tower_id"] == tid), None)
                        if cur and cur.get("front_confirmed"):
                            break
                        sleep(0.15)
                    self.inspect_target_pub.publish(String(data=""))

                    # Climb safely above towers before flying on to the next one.
                    self._ensure_safe_altitude(last_xy[0], last_xy[1], final_wp.yaw)
                    self._fly_safe_to(last_xy[0], last_xy[1], final_wp.yaw)
                    departure_tower = refined2
                    continue

                if len(inspected_ids) >= self.target_towers or last_inspected_tower is None:
                    break

                # Search from the last inspected tower along its axis for the next tower.
                anchor = last_inspected_tower
                fn = anchor.get("front_normal", [1.0, 0.0])
                next_ord = ordinals.get(len(inspected_ids) + 1, f"{len(inspected_ids) + 1}-ю")
                self._set_state(
                    "searching",
                    f"Ищет {next_ord} опору",
                    True,
                    f"Осмотрено {len(inspected_ids)}/{self.target_towers}, поиск вдоль оси от {anchor['tower_id']}",
                )
                found_new = False
                active_search_xy = None
                for wp in build_next_tower_search_waypoints(
                    (anchor["x"], anchor["y"]), (fn[0], fn[1]), towers, self.z_scan
                ):
                    if any(t["tower_id"] not in inspected_ids for t in self._get_towers_snapshot()):
                        found_new = True
                        break
                    if (
                        (active_search_xy is None or dist(active_search_xy, (wp.x, wp.y)) > 0.3)
                        and any(dist((wp.x, wp.y), prev) < 0.8 for prev in tried_search_spots)
                    ):
                        continue
                    self.log.info(f"[MISSION] Поиск {next_ord} опоры ({wp.label}): ({wp.x:.2f}, {wp.y:.2f})")
                    try:
                        if dist(last_xy, (wp.x, wp.y)) > 0.3:
                            active_search_xy = (wp.x, wp.y)
                            tried_search_spots.append((wp.x, wp.y))
                            self._fly_safe_transit(last_xy, (wp.x, wp.y), wp.yaw, around=departure_tower)
                            last_xy = (wp.x, wp.y)
                            departure_tower = None
                        self._navigate(
                            "aruco_map", timeout=25.0, x=wp.x, y=wp.y, z=wp.z, yaw=wp.yaw, speed=self.speed
                        )
                    except MissionAborted:
                        raise
                    except Exception as exc:
                        self.log.warning(f"[MISSION] Пропуск точки поиска {wp.label}: {exc}")
                        continue
                    sleep(0.45)
                    if any(t["tower_id"] not in inspected_ids for t in self._get_towers_snapshot()):
                        found_new = True
                        break

                if not found_new:
                    self.log.warning("[MISSION] Новые опоры вдоль линии не обнаружены, завершение обследования.")
                    break

            # Phase 3: Return home and land once.
            self._set_state(
                "returning",
                "Возврат на старт",
                True,
                f"Возврат в точку взлёта ({start_xy[0]:.2f}, {start_xy[1]:.2f})",
            )
            self._fly_safe_transit(last_xy, start_xy, pi)
            self._set_state("landing", "Посадка", True, "Выполнение посадки на старте")
            if not self.drone.land():
                raise RuntimeError("Clover2 не подтвердил команду посадки")
            self._wait_condition(
                lambda: self._landed_state == ExtendedState.LANDED_STATE_ON_GROUND and not self.drone.is_armed(),
                25.0,
                "Посадка и дизарм не подтверждены",
            )

            with self._lock:
                report = dict(self._insulators_report)
            if self.save_mission_log and report:
                try:
                    self.debug_dir.mkdir(parents=True, exist_ok=True)
                    out_path = self.debug_dir / datetime.now().strftime("mission_report_%Y%m%d_%H%M%S.json")
                    out_path.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n")
                    self.log.info(f"[MISSION] Итоговый отчёт сохранён в {out_path}")
                except OSError as exc:
                    self.log.warning(f"[MISSION] Не удалось сохранить отчёт в {self.debug_dir}: {exc}")

            self._set_state(
                "finished",
                "Миссия завершена",
                False,
                f"Обследование завершено: опор={len(inspected_ids)}, изоляторов={len(report.get('insulators', []))}",
            )

        except MissionAborted as exc:
            if self._kill_event.is_set():
                self.log.error(f"[MISSION] Аварийная остановка: {exc}")
            else:
                self._safe_land_only()
        except Exception as exc:
            self.log.error(f"[MISSION] Ошибка миссии: {exc}")
            self._set_state("error", "Ошибка миссии", False, str(exc))
            try:
                if self._landed_state != ExtendedState.LANDED_STATE_ON_GROUND:
                    self.drone.land()
            except Exception:
                pass


def main():
    # Clover2() initializes rclpy and spins its own background executor thread.
    manager = MissionManager()
    try:
        while rclpy.ok():
            sleep(0.25)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        manager.drone.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
