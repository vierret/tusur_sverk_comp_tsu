"""Single-drone mission executed through SSH inside the Obrik workspace."""

import fcntl
import json
import math
import signal
import sys
import threading
import time
from collections import deque
from pathlib import Path

import cv2
import numpy as np
import sverk_interfaces
from aruco_map.srv import SetMapFile
from detector_profile import load_profile

FRAME = "aruco_map"
MAP_NAME = "TUSUR.txt"
MAP_DIR = Path.home() / "sverk_ws/src/sverk_drone/odometry/aruco/aruco_map/config"


def radio_settings(sdk):
    from rcl_interfaces.srv import GetParameters
    from rcl_interfaces.msg import ParameterType

    fields = ("drone_id", "network_id", "espnow_channel")
    response = sdk.service.call("/swarm/get_parameters", GetParameters,
                                names=list(fields), timeout=4.0)
    if len(response.values) != len(fields) or any(value.type != ParameterType.PARAMETER_INTEGER for value in response.values):
        raise RuntimeError("Нода /swarm не вернула настройки ESP-NOW.")
    return {key: value.integer_value for key, value in zip(fields, response.values)}


def emit(phase, message, marker=None, **details):
    try:
        print(json.dumps({"phase": phase, "message": message, "marker": marker, **details}), flush=True)
    except BrokenPipeError:
        pass


class FlightStopped(Exception):
    pass


class ServiceBridge:
    """Expose offboard services under the names the swarm alpha expects.

    The image starts offboard_control without a namespace, so its real services
    are /set_trajectory and /emergency_stop. The swarm node checks
    /offboard_control/set_trajectory and /offboard_control/emergency_stop
    before accepting a protected trajectory goal; without them every goal is
    rejected. This bridge forwards the aliases to the real services.
    """

    def __init__(self):
        import rclpy
        from rclpy.executors import MultiThreadedExecutor
        from offboard_interfaces.srv import EmergencyStop, SetTrajectory

        if not rclpy.ok():
            rclpy.init()
        self.node = rclpy.create_node("snake_service_bridge")
        self.executor = MultiThreadedExecutor(num_threads=3)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()
        self.servers = []
        for srv_type, alias, source in (
            (SetTrajectory, "/offboard_control/set_trajectory", "/set_trajectory"),
            (EmergencyStop, "/offboard_control/emergency_stop", "/emergency_stop"),
        ):
            client = self.node.create_client(srv_type, source)
            if not client.wait_for_service(timeout_sec=1.0):
                continue
            self.servers.append(self.node.create_service(srv_type, alias, self.forward(client)))
        if self.servers:
            emit("bridge", "Подключил сервисы offboard_control для защищённой траектории.")

    def forward(self, client):
        def callback(request, response):
            future = client.call_async(request)
            deadline = time.monotonic() + 3
            while not future.done() and time.monotonic() < deadline:
                time.sleep(0.01)
            result = future.result() if future.done() else None
            if result is not None:
                for name in response.get_fields_and_field_types():
                    setattr(response, name, getattr(result, name))
            return response
        return callback

    def close(self):
        try:
            self.executor.shutdown()
            self.node.destroy_node()
        except Exception:
            pass


class FlightLink:
    def __init__(self):
        self.last = time.monotonic()
        self.stopped = threading.Event()
        threading.Thread(target=self.listen, daemon=True).start()

    def listen(self):
        for line in sys.stdin:
            if line.strip() == "ping":
                self.last = time.monotonic()
            elif line.strip() == "land":
                break
        self.stopped.set()

    def check(self):
        if self.stopped.is_set() or time.monotonic() - self.last > 4:
            raise FlightStopped("Получена команда посадки или потеряна связь с панелью.")


def load_map():
    markers = {}
    for line in (MAP_DIR / MAP_NAME).read_text().splitlines():
        content = line.partition("#")[0].split()
        if content:
            markers[int(content[0])] = (float(content[2]), float(content[3]))
    xs, ys = (sorted({coord[axis] for coord in markers.values()}) for axis in (0, 1))
    by_position = {position: marker for marker, position in markers.items()}
    if not (len(markers) == len(by_position) == 16 and len(xs) == len(ys) == 4):
        raise RuntimeError("На борту нужна прямоугольная карта TUSUR 4 × 4.")
    return [[by_position[x, y] for x in xs] for y in reversed(ys)], markers


def neighbors(grid, cells, marker):
    r, c = cells[marker]
    for i, j in ((r + 1, c), (r - 1, c), (r, c + 1), (r, c - 1)):
        if 0 <= i < 4 and 0 <= j < 4:
            yield grid[i][j]


def shortest_route(grid, start, target, blocked):
    cells = {marker: (r, c) for r, row in enumerate(grid) for c, marker in enumerate(row)}
    queue = deque([(start, [])])
    explored = {start, *blocked}
    while queue:
        marker, path = queue.popleft()
        if marker == target:
            return path
        for neighbor in neighbors(grid, cells, marker):
            if neighbor not in explored:
                explored.add(neighbor)
                queue.append((neighbor, [*path, neighbor]))
    return None


def next_patrol(grid, formation, parked, scanned):
    order = [marker for row, values in enumerate(reversed(grid))
             for marker in (values if row % 2 == 0 else values[::-1])]
    cells = {marker: (r, c) for r, row in enumerate(grid) for c, marker in enumerate(row)}
    queue = deque([(formation, None)])
    explored = {formation}
    reachable = {}
    while queue:
        body, next_step = queue.popleft()
        if next_step is not None:
            reachable.setdefault(body[0], next_step)
        for head in neighbors(grid, cells, body[0]):
            shifted = (head, *body[:-1])
            if head not in body and head not in parked and shifted not in explored:
                explored.add(shifted)
                queue.append((shifted, head if next_step is None else next_step))
    return next((reachable[cell] for cell in order if cell in reachable and cell not in scanned), None)


def field(message_type, *names):
    fields = message_type.get_fields_and_field_types()
    return next((name for name in names if name in fields), None)


def decode_radio(value):
    if isinstance(value, str):
        return value
    raw = bytes(value)
    if any(byte < 32 and byte not in (9, 10, 13) for byte in raw):
        return raw.hex(" ")
    return raw.decode("utf-8", errors="replace")


def radio_event(direction, own, peer, payload, delivery):
    text = decode_radio(payload)
    try:
        message = json.loads(text)
    except ValueError:
        message = None
    if isinstance(message, list) and len(message) == 5:
        _, command, sequence, target, lead = message
        names = {
            "prepare": "Запрос готовности", "ready": "Ведомый готов",
            "step": "Переход на метку", "arrived": "Прибытие подтверждено",
            "finish": "Команда посадки", "landed": "Посадка подтверждена",
        }
        if isinstance(command, str) and command in names:
            text = f"{names[command]} · шаг {sequence}"
            if target is not None:
                text += f" · ArUco {target}"
            if lead is not None:
                text += f" · ведущий на {lead}"
    emit("radio_log", text[:240], direction=direction, board=own, peer=peer, delivery=delivery)


class RadioLog:
    def __init__(self, sdk, own, on_receive=None):
        from swarm_interfaces.msg import SwarmMessage

        payload_field = field(SwarmMessage, "payload", "data")
        sender_field = field(SwarmMessage, "source_id", "sender_id", "src_id", "from_id", "drone_id")
        receiver_field = field(SwarmMessage, "target_id", "recipient_id", "dst_id", "to_id")
        if not payload_field or not sender_field:
            raise FlightStopped("Версия сообщения ESP-NOW на борту не поддерживается.")
        self.payload_field = payload_field
        self.sender_field = sender_field

        def received(message):
            radio_event("rx", own, getattr(message, sender_field), getattr(message, payload_field), "Получено")
            if on_receive:
                on_receive(message)

        def sent(message):
            recipient = getattr(message, receiver_field) if receiver_field else None
            radio_event("tx", own, recipient, getattr(message, payload_field), "Отправлено в /swarm/tx")

        sdk.topic.subscribe(SwarmMessage, "/swarm/rx", received)
        sdk.topic.subscribe(SwarmMessage, "/swarm/tx", sent)


class SwarmLink:
    """Addressed ESP-NOW messages and the vendor's protected trajectory action."""

    def __init__(self, mission):
        from rclpy.action import ActionClient
        from swarm_interfaces.action import SetTrajectoryWithAvoidance
        from swarm_interfaces.srv import SendMessage

        self.mission = mission
        self.sdk = mission.drone
        self.peer = mission.config["peer_id"]
        self.own = mission.config["radio_id"]
        self.session = mission.config["session"]
        params = radio_settings(self.sdk)
        if (params["drone_id"] != mission.config["radio_id"] or params["network_id"] != 11 or
                params["espnow_channel"] != mission.config["radio_channel"]):
            raise FlightStopped("Параметры ESP-NOW изменились после проверки.")
        self.action_type = SetTrajectoryWithAvoidance
        self.action = ActionClient(self.sdk.node, self.action_type, "/swarm/set_trajectory_with_avoidance")
        if not self.action.wait_for_server(timeout_sec=4):
            raise FlightStopped("Штатная защищённая траектория не запущена.")
        self.send_type = SendMessage
        self.target_field = field(SendMessage.Request, "target_id", "recipient_id", "dst_id", "to_id")
        self.send_field = field(SendMessage.Request, "payload", "data")
        if not self.target_field or not self.send_field:
            raise FlightStopped("Версия интерфейсов ESP-NOW на борту несовместима с миссией.")
        self.inbox = deque(maxlen=32)
        self.log = RadioLog(self.sdk, self.own, self.receive)

    def receive(self, message):
        if getattr(message, self.log.sender_field) != self.peer:
            return
        raw = getattr(message, self.log.payload_field)
        try:
            data = json.loads(raw if isinstance(raw, str) else bytes(raw))
            if isinstance(data, list) and len(data) == 5 and data[0] == self.session:
                self.inbox.append(data[1:])
        except (ValueError, TypeError):
            pass

    def send(self, command, sequence, target=None, leader=None):
        request = self.send_type.Request()
        data = json.dumps([self.session, command, sequence, target, leader], separators=(",", ":"))
        setattr(request, self.target_field, self.peer)
        if not isinstance(getattr(request, self.send_field), str):
            data = list(data.encode("ascii"))
        setattr(request, self.send_field, data)
        if hasattr(request, "retries"):
            request.retries = 2
        if hasattr(request, "timeout"):
            request.timeout = 1.5
        try:
            answer = self.sdk.service.call("/swarm/send", self.send_type, request, timeout=3.0)
        except Exception:
            radio_event("tx", self.own, self.peer, data, "Доставка не подтверждена")
            raise
        delivered = getattr(answer, "delivered", None)
        if delivered is None:
            delivered = getattr(answer, "success", getattr(answer, "ok", False))
        if not delivered:
            radio_event("tx", self.own, self.peer, data, "Доставка не подтверждена")
            raise FlightStopped(getattr(answer, "error", "") or "ESP-NOW не подтвердил доставку.")
        radio_event("tx", self.own, self.peer, data, "Доставка подтверждена")

    def wait(self, commands, sequence=None, timeout=22):
        until = time.monotonic() + timeout
        while time.monotonic() < until:
            if self.mission.arming_attempted:
                self.mission.telemetry()
            else:
                self.mission.read_state("map")
            while self.inbox:
                message = self.inbox.popleft()
                if message[0] in commands and (sequence is None or sequence == message[1]):
                    return message
            time.sleep(0.1)
        raise FlightStopped("Сосед не ответил по ESP-NOW.")

    def protected_navigate(self, point, yaw):
        goal = self.action_type.Goal()
        goal.x, goal.y, goal.z = point
        goal.yaw = yaw
        goal.frame_id = FRAME
        goal.auto_arm = False
        goal.peer_ids = [self.peer]
        goal.tolerance = 0.19
        goal.timeout = 13.0
        goal.hold_after_arrival = True
        pending = self.action.send_goal_async(goal)
        handle = None
        result = None
        try:
            until = time.monotonic() + 16
            while time.monotonic() < until:
                self.mission.telemetry()
                if pending.done() and handle is None:
                    handle = pending.result()
                    if not handle or not handle.accepted:
                        raise FlightStopped("Борт отклонил защищённую траекторию.")
                    result = handle.get_result_async()
                if result and result.done():
                    outcome = result.result().result
                    if not outcome.success or outcome.safety_stop:
                        raise FlightStopped(f"Защищённая траектория остановлена: {outcome.message}")
                    return
                time.sleep(0.1)
            raise FlightStopped("Защищённая траектория не завершилась вовремя.")
        finally:
            if handle is not None and handle.accepted and (result is None or not result.done()):
                handle.cancel_goal_async()

class BlobDetector:
    def __init__(self, profile):
        self.profile = profile
        self.reset()

    def reset(self):
        self.hits = 0
        self.misses = 0
        self.present = False
        self.area = 0.0

    def detect(self, frame):
        height, width = frame.shape[:2]
        ratio = min(1, 384 / max(height, width))
        small = cv2.resize(frame, (round(width * ratio), round(height * ratio)), interpolation=cv2.INTER_AREA)
        height, width = small.shape[:2]
        # The central part of the downward-looking frame represents the area beneath the drone.
        pad_y, pad_x = round(height * .15), round(width * .15)
        roi = small[pad_y:height - pad_y, pad_x:width - pad_x]
        hsv = cv2.cvtColor(roi.astype(np.float32) / 255, cv2.COLOR_BGR2HSV)
        saturation, value = hsv[:, :, 1] * 100, hsv[:, :, 2] * 100
        mask = (
            (saturation >= self.profile["min_saturation"]) & (saturation <= self.profile["max_saturation"]) &
            (value >= self.profile["min_value"]) & (value <= self.profile["max_value"])
        )
        if self.profile["use_hue"]:
            hue = np.abs(hsv[:, :, 0] - self.profile["hue"])
            mask &= np.minimum(hue, 360 - hue) <= self.profile["tolerance"]
        _, _, components, _ = cv2.connectedComponentsWithStats(mask.astype(np.uint8), connectivity=8)
        largest = int(components[1:, cv2.CC_STAT_AREA].max()) if len(components) > 1 else 0
        minimum = max(12, width * height * self.profile["area"] / 100)
        if largest >= minimum:
            self.hits += 1
            self.misses = 0
            self.area = 100 * largest / (width * height)
            if self.hits >= self.profile["frames"]:
                self.present = True
        else:
            self.hits = 0
            self.misses += 1
            if self.misses >= 2:
                self.present = False
                self.area = 0.0
        return self.present

    def report(self):
        emit(
            "detection",
            "Цель есть под ведущим." if self.present else "Цели нет под ведущим.",
            present=self.present, area=round(self.area, 2) if self.present else 0.0, color=self.profile["hex"],
        )


def watch_detection(link):
    profile = load_profile()
    if profile is None:
        raise FlightStopped("Выберите цвет в палитре и нажмите «Применить».")
    sdk = sverk_interfaces.init(Nodename="snake_detection_watch")
    detector = BlobDetector(profile)
    last_frame = last_read = time.monotonic()
    last_report = 0.0
    last_present = None
    failure = None
    ended = threading.Event()

    def on_frame(frame):
        nonlocal detector, last_frame, last_read, last_report, last_present, failure
        now = time.monotonic()
        if now - last_frame < .06:
            return
        last_frame = now
        try:
            if now - last_read >= .4:
                latest = load_profile()
                if latest is not None and latest != detector.profile:
                    detector = BlobDetector(latest)
                    last_present = None
                last_read = now
            present = detector.detect(frame)
            if present != last_present or now - last_report >= .8:
                detector.report()
                last_present, last_report = present, now
        except Exception as error:
            failure = error
            sdk.image.stop_stream()

    def guard():
        nonlocal failure
        while not ended.wait(.15):
            try:
                link.check()
            except FlightStopped:
                sdk.image.stop_stream()
                return
            if time.monotonic() - last_frame > 4:
                failure = FlightStopped("Камера ведущего не выдаёт кадры.")
                sdk.image.stop_stream()
                return

    watcher = threading.Thread(target=guard, daemon=True)
    try:
        emit("watch", "Жду результат обработки первого кадра.")
        watcher.start()
        sdk.image.stream(on_frame)
        if failure is not None:
            raise failure
        emit("ready", "Проверка детекции остановлена.")
    finally:
        ended.set()
        watcher.join()
        sdk.close()


class Mission:
    def __init__(self, drone, link, config):
        self.drone = drone
        self.link = link
        self.config = config
        self.arming_attempted = False
        self.marker = None
        self.swarm = None
        self.deadline = time.monotonic() + 180
    def read_state(self, frame):
        self.link.check()
        if time.monotonic() > self.deadline:
            raise FlightStopped("Истекло время миссии.")
        state = self.drone.control.get_telemetry(frame_id=frame, timeout=1.5)
        if not state.connected:
            raise FlightStopped("Нет связи с PX4.")
        return state

    def telemetry(self):
        return self.read_state("map")

    def ground_state(self):
        state = self.read_state("map")
        if state.armed:
            raise FlightStopped("PX4 уже вооружён. Новая миссия остановлена.")
        if not all(math.isfinite(value) for value in (state.x, state.y, state.z, state.yaw)):
            raise FlightStopped("PX4 не выдаёт локальную позицию для взлёта в системе body.")
        return state

    def verify_map(self):
        result = self.drone.service.call("/aruco/map/set_file", SetMapFile, timeout=4.0)
        if not result or not result.success or result.active_map_file != MAP_NAME or result.marker_count != 16:
            raise FlightStopped("На борту должна быть активна карта TUSUR.txt на 16 меток.")

    def preflight(self, markers):
        emit("check", "Проверяю PX4, карту ArUco и камеру.")
        self.verify_map()
        self.ground_state()
        if self.config["start"] not in markers:
            raise FlightStopped("Стартовая метка отсутствует в TUSUR.txt.")
        if self.drone.image.take_picture(timeout=2.0) is None:
            raise FlightStopped("Камера борта не выдаёт кадры.")

    def takeoff(self):
        ground = self.ground_state()
        height = self.config["height"]
        start = self.config["start"]
        emit("takeoff", f"Вертикальный взлёт на {height:g} м в системе body.", start)
        self.arming_attempted = True
        result = self.drone.control.navigate(
            x=0.0, y=0.0, z=height, yaw=0.0, frame_id="body",
            speed=self.config["speed"], auto_arm=True, timeout=5.0,
        )
        if not result.success:
            raise FlightStopped(f"PX4 отклонил взлёт: {result.message}")

        until = time.monotonic() + 13.0
        while time.monotonic() < until:
            state = self.read_state("map")
            if state.armed and math.isfinite(state.z) and abs(state.z - ground.z - height) <= 0.18:
                break
            time.sleep(0.13)
        else:
            raise FlightStopped("PX4 не подтвердил набор высоты.")

        emit("localize", "Высота набрана. Перехожу к точкам карты ArUco.", start)
        # yaw в map доступен всегда; aruco_map появится после захвата метки.
        yaw = self.read_state("map").yaw
        return yaw if math.isfinite(yaw) else 0.0

    def navigate(self, point, yaw, protected=False):
        state = self.telemetry()
        if not state.armed:
            raise FlightStopped("PX4 разоружён.")
        if protected:
            self.swarm.protected_navigate(point, yaw)
            return
        # navigate_wait следит за прибытием на борту (action /navigate_to),
        # без опроса телеметрии в aruco_map из Python.
        try:
            self.drone.control.navigate_wait(
                x=point[0], y=point[1], z=point[2], yaw=yaw, frame_id=FRAME,
                speed=self.config["speed"], auto_arm=False,
                tolerance=0.19, timeout=13.0,
            )
        except TimeoutError as error:
            raise FlightStopped(f"Не удалось достигнуть точки в {FRAME}: {error}")
        except RuntimeError as error:
            raise FlightStopped(f"Штатная навигация отклонила точку в {FRAME}: {error}")

    def scan(self, detector):
        detector.reset()
        for _ in range(detector.profile["frames"] + 3):
            self.telemetry()
            frame = self.drone.image.take_picture(timeout=1.0)
            if frame is None:
                raise FlightStopped("Потерян кадр камеры.")
            if detector.detect(frame):
                detector.report()
                return True
        detector.report()
        return False

    def run(self):
        grid, markers = load_map()
        start = self.config["start"]
        profile = None
        if self.config.get("slot", 0) == 0:
            profile = load_profile()
            if profile is None:
                raise FlightStopped("На ведущем нет профиля детекции. Выберите цвет в палитре и нажмите «Применить».")
        self.preflight(markers)
        if self.config.get("peer_id"):
            self.swarm = SwarmLink(self)
            if self.config["slot"] == 1:
                self.follow(grid, markers)
                return
            emit("check", "Проверяю обмен ESP-NOW с ведомым.")
            # A ready follower can start slightly later in its own SSH session.
            until = time.monotonic() + 16
            while True:
                self.link.check()
                try:
                    self.swarm.send("prepare", 0)
                    self.swarm.wait(("ready",), 0, timeout=3)
                    break
                except FlightStopped:
                    if time.monotonic() >= until:
                        raise
                    time.sleep(0.35)
        if self.config["check_only"]:
            emit("ready", "Наземная проверка пройдена. Координаты ArUco использую при обходе.", start)
            return
        detector = BlobDetector(profile)
        yaw = self.takeoff()
        z = self.config["height"]
        scanned = set()
        found = 0
        body = [start]
        sequence = 0
        marker = start
        while marker is not None:
            self.marker = marker
            physical_wing = self.swarm is not None and len(body) >= 2
            previous = body[:]
            body[0] = marker
            self.navigate((*markers[marker], z), yaw, protected=physical_wing)
            emit("search", f"Прибыл на ArUco {marker:02d}.", marker, arrived=True)
            if physical_wing:
                sequence += 1
                self.swarm.send("step", sequence, previous[0], marker)
                self.swarm.wait(("arrived",), sequence)
                body[1] = previous[0]
            for slot in range(2 if physical_wing else 1, len(body)):
                body[slot] = previous[slot - 1]
                emit("trail", f"Виртуальный дрон {slot + 1:02d} на ArUco {body[slot]:02d}.",
                     body[slot], arrived=True, virtual_slot=slot)
            detected = marker not in scanned and self.scan(detector)
            scanned.add(marker)
            if detected:
                found += 1
                emit("hold", f"Найдена цветная цель на ArUco {marker:02d}.", marker, color=profile["hex"])
                until = time.monotonic() + 1.5
                while time.monotonic() < until:
                    self.telemetry()
                    time.sleep(0.2)
            if len(body) < min(3, 1 + found):
                slot = len(body)
                joining_marker = previous[slot - 1]
                if joining_marker not in body:
                    if self.swarm and slot == 1:
                        sequence += 1
                        self.swarm.send("step", sequence, joining_marker, marker)
                        self.swarm.wait(("arrived",), sequence, timeout=65)
                    else:
                        emit("trail", f"Виртуальный дрон {slot + 1:02d} присоединился на ArUco {joining_marker:02d}.",
                             joining_marker, arrived=True, virtual_slot=slot)
                    body.append(joining_marker)
            parked = set(self.config["blocked"])
            if self.swarm and len(body) >= 2:
                parked.discard(self.config["peer_start"])
            marker = next_patrol(grid, tuple(body), parked, scanned)
        emit("search", f"Облёт завершён. Найдено целей: {found}.", self.marker)
        if self.swarm:
            self.swarm.send("finish", sequence + 1)
            self.swarm.wait(("landed",), sequence + 1, timeout=28)

    def follow(self, grid, markers):
        current = self.config["start"]
        z = self.config["height"]
        yaw = 0.0
        emit("check", "Дрон 02 ожидает ведущего по ESP-NOW.", current)
        self.swarm.wait(("prepare",), 0, timeout=20)
        self.swarm.send("ready", 0)
        if self.config["check_only"]:
            emit("ready", "Дрон 02 прошёл проверку ESP-NOW.", current)
            return
        last_sequence = 0
        while True:
            command, sequence, target, lead = self.swarm.wait(("prepare", "step", "finish"), timeout=180)
            if command == "prepare":
                self.swarm.send("ready", 0)
                continue
            if type(sequence) is not int or sequence != last_sequence + 1:
                raise FlightStopped("Нарушена последовательность команд ESP-NOW.")
            last_sequence = sequence
            if command == "finish":
                if self.arming_attempted:
                    self.land()
                    self.arming_attempted = False
                self.swarm.send("landed", sequence)
                emit("done", "Дрон 02 на земле.", self.marker)
                return
            if target not in markers or lead not in markers or target == lead or current == lead:
                raise FlightStopped("Ведомый получил занятую или неизвестную метку.")
            if not self.arming_attempted:
                route = shortest_route(grid, current, target, {lead})
                if route is None:
                    raise FlightStopped("Ведомому не удалось построить путь к предыдущей метке.")
                yaw = self.takeoff()
                for step in route:
                    self.navigate((*markers[step], z), yaw, protected=True)
            elif math.dist(markers[current], markers[target]) == 1:
                self.navigate((*markers[target], z), yaw, protected=True)
            else:
                raise FlightStopped("Ведомому предложен переход через несоседнюю метку.")
            self.marker = current = target
            emit("search", f"Дрон 02 занял ArUco {target:02d}.", target, arrived=True)
            self.swarm.send("arrived", sequence)

    def land(self):
        emit("land", "Отправляю команду посадки.", self.marker)
        result = self.drone.control.land(timeout=5.0)
        if not result.success:
            raise RuntimeError(result.message)
        until = time.monotonic() + 20
        while time.monotonic() < until:
            state = self.drone.control.get_telemetry(timeout=1.5)
            if state.connected and not state.armed:
                return
            time.sleep(0.2)
        raise RuntimeError("PX4 не подтвердил разоружение после команды посадки.")


def main():
    config = json.loads(sys.stdin.readline())
    if config.get("radio_only"):
        sdk = sverk_interfaces.init(Nodename="snake_radio_check")
        try:
            emit("radio", "Настройки ESP-NOW прочитаны.", settings=radio_settings(sdk))
        finally:
            sdk.close()
        return
    link = FlightLink()
    for signum in (signal.SIGTERM, signal.SIGHUP, signal.SIGINT):
        signal.signal(signum, lambda *_: link.stopped.set())
    if config.get("detect_only"):
        watch_detection(link)
        return
    if config.get("listen_only"):
        sdk = sverk_interfaces.init(Nodename="snake_radio_monitor")
        try:
            params = radio_settings(sdk)
            RadioLog(sdk, params["drone_id"])
            emit("listen", f"Слушаю ID {params['drone_id']} · сеть {params['network_id']} · канал {params['espnow_channel']}.")
            try:
                while True:
                    link.check()
                    sdk.topic.spin_once(timeout_sec=0.2)
            except FlightStopped:
                emit("ready", "Прослушивание остановлено.")
        finally:
            sdk.close()
        return
    with open("/tmp/obrik-snake-flight.lock", "a", encoding="utf-8") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            emit("error", "На борту уже выполняется другая миссия «Змейка».")
            return
        drone = sverk_interfaces.init(Nodename="snake_leader")
        bridge = ServiceBridge()
        mission = Mission(drone, link, config)
        error = None
        try:
            mission.run()
        except Exception as exc:
            error = str(exc)
            if mission.arming_attempted:
                emit("stopping", error, mission.marker)
        finally:
            try:
                if mission.arming_attempted:
                    mission.land()
                    emit("done", "Посадка подтверждена." if not error else f"Посадка подтверждена. {error}", mission.marker)
                elif error:
                    emit("error", error, mission.marker)
            except Exception as exc:
                emit("error", f"Посадка не подтверждена: {exc}", mission.marker)
            finally:
                bridge.close()
                drone.close()


if __name__ == "__main__":
    try:
        main()
    except Exception as error:
        emit("error", str(error))
