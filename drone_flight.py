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
TARGET_COUNT = 2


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


def formation_paths(grid, formation, parked):
    cells = {marker: (r, c) for r, row in enumerate(grid) for c, marker in enumerate(row)}
    queue = deque([(formation, ())])
    explored = {formation}
    while queue:
        body, path = queue.popleft()
        yield body, path
        for head in neighbors(grid, cells, body[0]):
            shifted = (head, *body[:-1])
            if head not in body and head not in parked and shifted not in explored:
                explored.add(shifted)
                queue.append((shifted, (*path, head)))


def next_patrol(grid, formation, parked, scanned):
    order = [marker for row, values in enumerate(reversed(grid))
             for marker in (values if row % 2 == 0 else values[::-1])]
    reachable = {}
    for body, path in formation_paths(grid, formation, parked):
        if path:
            reachable.setdefault(body[0], path[0])
    return next((reachable[cell] for cell in order if cell in reachable and cell not in scanned), None)


def rectangle_plan(grid, formation, parked):
    # Prefer the inner loop. Larger loops share the same center.
    rectangles = []
    for top, bottom, left, right in ((1, 2, 1, 2), (1, 2, 0, 3), (0, 3, 1, 2), (0, 3, 0, 3)):
        ring = (
            grid[top][left:right + 1]
            + [grid[row][right] for row in range(top + 1, bottom + 1)]
            + list(reversed(grid[bottom][left:right]))
            + [grid[row][left] for row in range(bottom - 1, top, -1)]
        )
        if parked.isdisjoint(ring):
            rectangles.append(ring)
    if not rectangles:
        return None

    states = list(formation_paths(grid, formation, parked))
    for ring in rectangles:
        for body, approach in states:
            if body[0] not in ring:
                continue
            start = ring.index(body[0])
            for direction in (1, -1):
                # Keep moving until the last follower has completed the lap.
                lap = tuple(ring[(start + direction * step) % len(ring)]
                            for step in range(1, len(ring) + len(body)))
                positions = body
                for marker in lap:
                    if marker in positions:
                        break
                    positions = (marker, *positions[:-1])
                else:
                    return ring, (*approach, *lap)
    return None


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
        _, command, sequence, target, occupied = message
        names = {
            "prepare": "Запрос готовности", "ready": "Ведомый готов",
            "step": "Переход на метку", "arrived": "Прибытие подтверждено",
            "finish": "Команда посадки", "landed": "Посадка подтверждена",
            "retired": "Ведомый сел и вышел из змейки",
        }
        if isinstance(command, str) and command in names:
            text = f"{names[command]} · шаг {sequence}"
            if target is not None:
                text += f" · ArUco {target}"
            if occupied:
                text += f" · занятые клетки: {occupied}"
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
    """Addressed ESP-NOW messages between the leader and its followers."""

    def __init__(self, mission):
        from swarm_interfaces.srv import SendMessage

        self.mission = mission
        self.sdk = mission.drone
        self.own = mission.config["radio_id"]
        self.session = mission.config["session"]
        params = radio_settings(self.sdk)
        if (params["drone_id"] != mission.config["radio_id"] or params["network_id"] != 11 or
                params["espnow_channel"] != mission.config["radio_channel"]):
            raise FlightStopped("Параметры ESP-NOW изменились после проверки.")
        self.send_type = SendMessage
        self.target_field = field(SendMessage.Request, "target_id", "recipient_id", "dst_id", "to_id")
        self.send_field = field(SendMessage.Request, "payload", "data")
        if not self.target_field or not self.send_field:
            raise FlightStopped("Версия интерфейсов ESP-NOW на борту несовместима с миссией.")
        self.inboxes = {peer: deque(maxlen=32) for peer in mission.config["radio_peers"]}
        self.log = RadioLog(self.sdk, self.own, self.receive)

    def receive(self, message):
        inbox = self.inboxes.get(getattr(message, self.log.sender_field))
        if inbox is None:
            return
        raw = getattr(message, self.log.payload_field)
        try:
            data = json.loads(raw if isinstance(raw, str) else bytes(raw))
            if isinstance(data, list) and len(data) == 5 and data[0] == self.session:
                inbox.append(data[1:])
        except (ValueError, TypeError):
            pass

    def send(self, peer, command, sequence, target=None, occupied=None, *, allow_ack_timeout=False):
        request = self.send_type.Request()
        data = json.dumps([self.session, command, sequence, target, occupied], separators=(",", ":"))
        setattr(request, self.target_field, peer)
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
            radio_event("tx", self.own, peer, data, "Доставка не подтверждена")
            raise
        delivered = getattr(answer, "delivered", None)
        if delivered is None:
            delivered = getattr(answer, "success", getattr(answer, "ok", False))
        if not delivered:
            radio_event("tx", self.own, peer, data, "Доставка не подтверждена")
            error = getattr(answer, "error", "")
            if allow_ack_timeout and error.strip().lower() == "ack timeout":
                return False
            raise FlightStopped(error or "ESP-NOW не подтвердил доставку.")
        radio_event("tx", self.own, peer, data, "Доставка подтверждена")
        return True

    def wait(self, peer, commands, sequence=None, timeout=22):
        inbox = self.inboxes[peer]
        until = time.monotonic() + timeout
        while time.monotonic() < until:
            if self.mission.arming_attempted:
                self.mission.telemetry()
            else:
                self.mission.read_state("map")
            while inbox:
                message = inbox.popleft()
                if message[0] in commands and (sequence is None or sequence == message[1]):
                    return message
            time.sleep(0.1)
        raise FlightStopped(f"Борт ESP-NOW {peer} не ответил.")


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
        self.map_yaw = 0.0
        self.map_z = 0.0
        self.frame_cos = 1.0
        self.frame_sin = 0.0
        self.frame_dx = 0.0
        self.frame_dy = 0.0
        self.takeoff_ground = None
        self.horizontal_started = False
        self.world_pose_stamp = 0

    def read_state(self, frame, timeout=1.5):
        self.link.check()
        if time.monotonic() > self.deadline:
            raise FlightStopped("Истекло время миссии.")
        state = self.drone.control.get_telemetry(frame_id=frame, timeout=timeout)
        if not state.connected:
            raise FlightStopped("Нет связи с PX4.")
        return state

    def telemetry(self):
        return self.read_state("map")

    def ground_state(self):
        # A fresh SSH runner can need longer to discover the ROS service.
        state = self.read_state("map", timeout=5.0)
        if state.armed:
            raise FlightStopped("PX4 уже вооружён. Новая миссия остановлена.")
        if not all(math.isfinite(value) for value in (state.x, state.y, state.z, state.yaw)):
            raise FlightStopped("PX4 не выдаёт локальную позицию для взлёта в системе body.")
        return state

    def verify_map(self):
        error = None
        for attempt in range(2):
            try:
                result = self.drone.service.call("/aruco/map/set_file", SetMapFile, timeout=10.0)
                if result and result.success and result.active_map_file == MAP_NAME and result.marker_count == 16:
                    return
                error = "На борту должна быть активна карта TUSUR.txt на 16 меток."
            except Exception as exc:
                error = f"Сервис карты ArUco не ответил: {exc}"
            if attempt == 0:
                time.sleep(1.0)
        raise FlightStopped(error or "Сервис карты ArUco не ответил.")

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
        self.takeoff_ground = ground
        height = self.config["height"]
        start = self.config["start"]
        self.map_yaw = ground.yaw if math.isfinite(ground.yaw) else 0.0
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

        emit("localize", "Высота набрана. Жду локализацию ArUco.", start)
        self.wait_pose()
        # Like the vendor's square_mission example: fly in the map frame and
        # convert ArUco cells once through the drone's own pose pair.
        pose_map = self.read_state("map")
        pose_aruco = self.read_state(FRAME)
        angle = pose_map.yaw - pose_aruco.yaw
        self.frame_cos, self.frame_sin = math.cos(angle), math.sin(angle)
        self.frame_dx = pose_map.x - (self.frame_cos * pose_aruco.x - self.frame_sin * pose_aruco.y)
        self.frame_dy = pose_map.y - (self.frame_sin * pose_aruco.x + self.frame_cos * pose_aruco.y)
        self.map_z = pose_map.z
        emit("localize", "Локализация ArUco есть. Перехожу к точкам карты.", start)
        return self.map_yaw

    def to_map(self, x, y):
        return (
            self.frame_dx + self.frame_cos * x - self.frame_sin * y,
            self.frame_dy + self.frame_sin * x + self.frame_cos * y,
        )

    def wait_pose(self, timeout=8.0):
        until = time.monotonic() + timeout
        while time.monotonic() < until:
            try:
                state = self.read_state(FRAME)
            except TimeoutError:
                state = None
            if state is not None and all(
                math.isfinite(value) for value in (state.x, state.y, state.z, state.yaw)
            ):
                return
            time.sleep(0.25)
        raise FlightStopped("Нет локализации ArUco после взлёта.")

    def navigate(self, point, yaw, attempts=2):
        state = self.telemetry()
        if not state.armed:
            raise FlightStopped("PX4 разоружён.")
        x, y = self.to_map(point[0], point[1])
        # Как в примере square_mission: полёт в map, высота от старта, без TF на каждую точку.
        last_error = None
        for attempt in range(attempts):
            if self.config.get("slot"):
                self.follower_pose()
                self.horizontal_started = True
            try:
                self.drone.control.navigate_wait(
                    x=x, y=y, z=self.map_z, yaw=yaw, frame_id="map",
                    speed=self.config["speed"], auto_arm=False,
                    tolerance=0.25, timeout=60.0,
                )
            except TimeoutError as error:
                last_error = f"Не удалось достигнуть точки: {error}"
            except RuntimeError as error:
                last_error = f"Штатная навигация отклонила точку: {error}"
            else:
                if self.config.get("slot"):
                    self.follower_pose(point)
                return
            if attempt + 1 < attempts:
                time.sleep(1.0)
        raise FlightStopped(last_error)

    def remember_world_pose(self, message):
        stamp = message.header.stamp
        self.world_pose_stamp = stamp.sec * 1_000_000_000 + stamp.nanosec

    def follower_pose(self, point=None):
        state = self.read_state(FRAME if point is not None else "map")
        if not state.armed or state.mode.upper() != "OFFBOARD":
            raise FlightStopped(f"PX4 ведомого вне OFFBOARD ({state.mode}).")
        age = self.drone.node.get_clock().now().nanoseconds - self.world_pose_stamp
        if not 0 <= age < 500_000_000:
            raise FlightStopped("У ведомого нет свежей позы ArUco.")
        if point is not None and (
            not all(math.isfinite(value) for value in (state.x, state.y))
            or math.dist((state.x, state.y), point[:2]) > 0.35
        ):
            raise FlightStopped("Позиция ведомого по ArUco не совпала с ожидаемой клеткой.")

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

    def prepare_follower(self, peer):
        until = time.monotonic() + 16
        while True:
            self.link.check()
            try:
                # The ready reply proves that prepare arrived even if the radio ACK was lost.
                self.swarm.send(peer, "prepare", 0, allow_ack_timeout=True)
                self.swarm.wait(peer, ("ready",), 0, timeout=3)
                return
            except FlightStopped:
                if time.monotonic() >= until:
                    raise
                time.sleep(0.35)

    def move_follower(self, peer, sequence, target, occupied, timeout):
        if target in occupied:
            raise FlightStopped(f"Клетка ArUco {target:02d} уже занята.")
        self.swarm.send(peer, "step", sequence, target, sorted(occupied))
        command, _, confirmed, _ = self.swarm.wait(peer, ("arrived", "retired"), sequence, timeout=timeout)
        if command == "retired":
            if type(confirmed) is not int or not 0 <= confirmed <= 15 or confirmed in occupied:
                raise FlightStopped(f"Борт ESP-NOW {peer} не подтвердил свободную клетку посадки.")
            return confirmed
        if confirmed != target:
            raise FlightStopped(f"Борт ESP-NOW {peer} подтвердил не ту клетку.")
        return None

    def run(self):
        grid, markers = load_map()
        start = self.config["start"]
        slot = self.config.get("slot", 0)
        if "radio_peers" not in self.config:
            peer = self.config.get("peer_id")
            self.config["radio_peers"] = [peer] if peer else []
        peers = self.config["radio_peers"]
        if slot and not peers:
            raise FlightStopped("Ведомому не назначен ведущий ESP-NOW.")
        profile = None
        if slot == 0:
            profile = load_profile()
            if profile is None:
                raise FlightStopped("На ведущем нет профиля детекции. Выберите цвет в палитре и нажмите «Применить».")
        self.preflight(markers)
        if peers:
            self.swarm = SwarmLink(self)
            if slot:
                self.follow(grid, markers, peers[0])
                return
            for peer in peers:
                emit("check", f"Проверяю обмен ESP-NOW с бортом {peer}.")
                self.prepare_follower(peer)
        if self.config["check_only"]:
            emit("ready", "Наземная проверка пройдена. Координаты ArUco использую при обходе.", start)
            return
        detector = BlobDetector(profile)
        yaw = self.takeoff()
        z = self.config["height"]
        scanned = set()
        found = 0
        body = {0: start}
        parked = set(self.config["blocked"])
        retired = set()
        join_after = {1: 1, 2: 2}
        sequences = dict.fromkeys(peers, 0)
        rectangle_steps = None
        marker = start
        while marker is not None:
            on_rectangle = found == TARGET_COUNT
            previous_slots = tuple(body)
            previous_parked = parked.copy()
            self.marker = marker
            if marker in parked or (marker in body.values() and marker != body[0]):
                raise FlightStopped(f"Клетка ArUco {marker:02d} уже занята.")
            previous = list(body.values())
            body[0] = marker
            self.navigate((*markers[marker], z), yaw)
            phase = "rectangle_move" if on_rectangle else "search"
            emit(phase, f"Прибыл на ArUco {marker:02d}.", marker, arrived=True)
            for slot, target in zip(list(body)[1:], previous):
                if slot <= len(peers):
                    peer = peers[slot - 1]
                    sequences[peer] += 1
                    occupied = (set(body.values()) - {body[slot]}) | parked
                    landed = self.move_follower(peer, sequences[peer], target, occupied, timeout=60)
                    if landed is not None:
                        retired.add(slot)
                        parked.add(landed)
                        del body[slot]
                        if slot == 1 and 2 <= len(peers) and 2 not in body:
                            join_after[2] = min(TARGET_COUNT, max(join_after[2], found + 1))
                        break
                else:
                    emit("trail", f"Виртуальный дрон {slot + 1:02d} на ArUco {target:02d}.",
                         target, arrived=True, virtual_slot=slot)
                body[slot] = target
            if not on_rectangle and marker not in scanned:
                scanned.add(marker)
                if self.scan(detector):
                    found += 1
                    emit("hold", f"Найдена цветная цель на ArUco {marker:02d}.", marker, color=profile["hex"])
                    until = time.monotonic() + 1.5
                    while time.monotonic() < until:
                        self.telemetry()
                        time.sleep(0.2)
            for slot, required in join_after.items():
                if slot in body or slot in retired:
                    continue
                joining_marker = previous[-1]
                if found >= required and joining_marker not in body.values() and joining_marker not in parked:
                    if slot <= len(peers):
                        peer = peers[slot - 1]
                        start_marker = self.config["blocked"][slot - 1]
                        occupied = set(body.values()) | (parked - {start_marker})
                        if shortest_route(grid, start_marker, joining_marker, occupied) is not None:
                            sequences[peer] += 1
                            landed = self.move_follower(peer, sequences[peer], joining_marker, occupied, timeout=65)
                            parked.remove(start_marker)
                            if landed is None:
                                body[slot] = joining_marker
                            else:
                                retired.add(slot)
                                parked.add(landed)
                                if slot == 1:
                                    join_after[2] = min(TARGET_COUNT, max(join_after[2], found + 1))
                    else:
                        emit("trail", f"Виртуальный дрон {slot + 1:02d} присоединился на ArUco {joining_marker:02d}.",
                             joining_marker, arrived=True, virtual_slot=slot)
                        body[slot] = joining_marker
                break
            formation = tuple(body.values())
            if found < TARGET_COUNT:
                marker = next_patrol(grid, formation, parked, scanned)
                continue
            if rectangle_steps is None or tuple(body) != previous_slots or parked != previous_parked:
                plan = rectangle_plan(grid, formation, parked)
                if plan is None:
                    emit("rectangle_unavailable", "Свободного маршрута вокруг центра нет. Перехожу к посадке.",
                         marker, rectangle=[])
                    break
                ring, steps = plan
                rectangle_steps = deque(steps)
                emit("rectangle", "Поиск закончен. Летим по прямоугольнику вокруг центра.", marker, rectangle=ring)
            if not rectangle_steps:
                emit("rectangle_move", "Круг вокруг центра завершён.", marker)
            marker = rectangle_steps.popleft() if rectangle_steps else None
        emit("search", f"Миссия завершает облёт. Найдено целей: {found}.", self.marker)
        for slot, peer in reversed(list(enumerate(peers, 1))):
            if slot in retired:
                continue
            sequence = sequences[peer] + 1
            self.swarm.send(peer, "finish", sequence)
            self.swarm.wait(peer, ("landed",), sequence, timeout=28)

    def follow(self, grid, markers, leader):
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from rclpy.qos import qos_profile_sensor_data

        self.marker = current = self.config["start"]
        name = f"Дрон {self.config['slot'] + 1:02d}"
        z = self.config["height"]
        yaw = 0.0
        emit("check", f"{name} ожидает ведущего по ESP-NOW.", current)
        self.swarm.wait(leader, ("prepare",), 0, timeout=40)
        if self.config["check_only"]:
            for attempt in range(3):
                self.link.check()
                if self.swarm.send(leader, "ready", 0, allow_ack_timeout=True):
                    break
                if attempt < 2:
                    time.sleep(0.25)
            emit("ready", f"{name} прошёл проверку ESP-NOW.", current)
            return
        self.swarm.send(leader, "ready", 0, allow_ack_timeout=True)
        self.drone.topic.subscribe(
            PoseWithCovarianceStamped, "/aruco/world_pose", self.remember_world_pose, qos_profile_sensor_data,
        )
        last_sequence = 0
        while True:
            command, sequence, target, occupied = self.swarm.wait(leader, ("prepare", "step", "finish"), timeout=180)
            if command == "prepare":
                self.swarm.send(leader, "ready", 0, allow_ack_timeout=True)
                continue
            if type(sequence) is not int or sequence != last_sequence + 1:
                raise FlightStopped("Нарушена последовательность команд ESP-NOW.")
            last_sequence = sequence
            if command == "finish":
                if self.arming_attempted:
                    self.land()
                    self.arming_attempted = False
                self.swarm.send(leader, "landed", sequence)
                emit("done", f"{name} на земле.", self.marker)
                return
            if (
                type(target) is not int or target not in markers or not isinstance(occupied, list)
                or not 1 <= len(occupied) <= 2
                or any(type(cell) is not int or cell not in markers for cell in occupied)
                or target in occupied or current in occupied
            ):
                raise FlightStopped("Ведомый получил занятую или неизвестную метку.")
            try:
                route = shortest_route(grid, current, target, occupied)
                if route is None:
                    raise FlightStopped("Ведомому не удалось построить путь в обход занятых клеток.")
                if not self.arming_attempted:
                    yaw = self.takeoff()
                    self.follower_pose(markers[current])
                for step in route:
                    self.navigate((*markers[step], z), yaw)
                    self.marker = step
            except (FlightStopped, RuntimeError, TimeoutError) as error:
                if self.arming_attempted:
                    self.retire_follower(leader, sequence, name, markers, error)
                    return
                raise
            self.marker = current = target
            emit("search", f"{name} занял ArUco {target:02d}.", target, arrived=True)
            self.swarm.send(leader, "arrived", sequence, target)

    def retire_follower(self, leader, sequence, name, markers, error):
        emit("follower_recovery", str(error), self.marker)
        ground = self.takeoff_ground
        expected = self.to_map(*markers[self.marker]) if self.horizontal_started else (ground.x, ground.y)
        state = self.land()
        self.arming_attempted = False
        if (
            not all(math.isfinite(value) for value in (state.x, state.y, state.z))
            or math.dist((state.x, state.y), expected) > 0.30
            or abs(state.z - ground.z) > 0.30
        ):
            raise FlightStopped(f"{name} сел, но клетка посадки не подтверждена.")
        self.link.check()
        self.swarm.send(leader, "retired", sequence, self.marker, allow_ack_timeout=True)
        emit("done", f"{name} сел на ArUco {self.marker:02d} и вышел из змейки. {error}", self.marker, arrived=True)

    def land(self):
        try:
            state = self.drone.control.get_telemetry(frame_id="map", timeout=1.5)
        except (RuntimeError, TimeoutError):
            pass
        else:
            if state.connected and not state.armed:
                return state
        emit("land", "Отправляю команду посадки.", self.marker)
        result = self.drone.control.land(timeout=5.0)
        until = time.monotonic() + 20
        while time.monotonic() < until:
            state = self.drone.control.get_telemetry(frame_id="map", timeout=1.5)
            if state.connected and not state.armed:
                return state
            time.sleep(0.2)
        raise RuntimeError(result.message if not result.success else "PX4 не подтвердил разоружение после команды посадки.")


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
                drone.close()


if __name__ == "__main__":
    try:
        main()
    except Exception as error:
        emit("error", str(error))
