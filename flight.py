"""Start and supervise the leader mission through the existing SSH service."""

import base64
import errno
import json
import math
import os
from pathlib import Path
import secrets
import shlex
import subprocess
import tempfile
import threading
import time
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager

RUNNER = Path(__file__).with_name("drone_flight.py")
PROFILE_RUNNER = Path(__file__).with_name("detector_profile.py")
FINAL_STATES = {"done", "ready", "error"}
DRONE_USER = "sverk"
DRONE_PASSWORD = DRONE_USER
SWARM_NETWORK_ID = 11
LOG_DIR = Path(__file__).with_name("logs")


def flight_options(data):
    def integer(key, low, high):
        value = data.get(key)
        if type(value) is not int or not low <= value <= high:
            raise ValueError(f"Недопустимый параметр: {key}")
        return value

    def number(key, low, high):
        value = data.get(key)
        if type(value) not in (int, float) or not math.isfinite(value) or not low <= value <= high:
            raise ValueError(f"Недопустимый параметр: {key}")
        return value

    def numbers(key, low, high, limit):
        values = data.get(key)
        if not isinstance(values, list) or len(values) > limit or any(
            type(value) is not int or not low <= value <= high for value in values
        ):
            raise ValueError(f"Недопустимый параметр: {key}")
        return list(dict.fromkeys(values))

    return {
        "start": integer("start", 0, 15),
        "blocked": numbers("blocked", 0, 15, 2),
        "height": number("height", 0.5, 1.2),
        "speed": number("speed", 0.2, 0.5),
        "check_only": data["action"] == "check",
    }


def ssh_command(address, interface, profile_only=False):
    profile = base64.b64encode(PROFILE_RUNNER.read_bytes()).decode("ascii")
    if profile_only:
        code = f"import base64; exec(base64.b64decode('{profile}'))"
        remote = ""
    else:
        runner = base64.b64encode(RUNNER.read_bytes()).decode("ascii")
        code = (
            "import base64, sys, types; module = types.ModuleType('detector_profile'); "
            f"exec(base64.b64decode('{profile}'), module.__dict__); "
            "sys.modules['detector_profile'] = module; "
            f"exec(base64.b64decode('{runner}'))"
        )
        remote = "source /opt/ros/humble/setup.bash && source ~/sverk_ws/install/setup.bash && "
    remote += "python3 -u -c " + shlex.quote(code)
    command = [
        "ssh", "-T", "-F", "/dev/null", "-o", "ConnectTimeout=6",
        "-o", "StrictHostKeyChecking=accept-new", "-o", "NumberOfPasswordPrompts=1",
        "-o", "ServerAliveInterval=2", "-o", "ServerAliveCountMax=2",
        "-o", "PreferredAuthentications=publickey,password",
    ]
    if interface:
        command.extend(["-o", "ProxyCommand=nc -b " + shlex.quote(interface) + " -w 15 %h %p"])
    return [*command, DRONE_USER + "@" + address, remote]


def offer_password(fifo, process):
    """Deliver the password once over a private pipe, only if SSH requests it."""
    end = time.monotonic() + 8
    while process.poll() is None and time.monotonic() < end:
        try:
            fd = os.open(fifo, os.O_WRONLY | os.O_NONBLOCK)
        except OSError as error:
            if error.errno != errno.ENXIO:
                return
            time.sleep(0.05)
        else:
            with os.fdopen(fd, "w", encoding="utf-8") as pipe:
                try:
                    pipe.write(DRONE_PASSWORD + "\n")
                except BrokenPipeError:
                    pass
            return


@contextmanager
def board_session(address, interface, config, *, profile_only=False):
    with tempfile.TemporaryDirectory(prefix="obrik-ssh-") as directory:
        temp = Path(directory)
        fifo = temp / "password"
        os.mkfifo(fifo, 0o600)
        helper = temp / "askpass"
        helper.write_text('#!/bin/sh\nexec /bin/cat "$OBRIK_PASSWORD_FIFO"\n', encoding="utf-8")
        helper.chmod(0o700)
        environment = {
            **os.environ,
            "SSH_ASKPASS": str(helper), "SSH_ASKPASS_REQUIRE": "force",
            "OBRIK_PASSWORD_FIFO": str(fifo),
        }
        with subprocess.Popen(
            ssh_command(address, interface, profile_only), stdin=subprocess.PIPE, stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT, text=True, encoding="utf-8",
            errors="replace", env=environment, start_new_session=True,
        ) as process:
            writer = threading.Thread(target=offer_password, args=(fifo, process), daemon=True)
            writer.start()
            try:
                process.stdin.write(json.dumps(config) + "\n")
                process.stdin.flush()
                yield process
            finally:
                process.stdin.close()
                writer.join(timeout=9)


def detector_on_board(address, interface, request):
    result = None
    detail = ""
    with board_session(address, interface, request, profile_only=True) as process:
        timer = threading.Timer(14, process.terminate)
        timer.start()
        try:
            for line in process.stdout:
                try:
                    event = json.loads(line)
                except ValueError:
                    detail = line.strip()[:200]
                    continue
                if isinstance(event, dict):
                    result = event
            process.wait()
        finally:
            timer.cancel()
        if process.returncode == 0 and result is not None and "profile" in result:
            return result
    reason = result.get("error", detail) if result else detail
    raise RuntimeError(f"Дрон {address} не подтвердил операцию с профилем. {reason}".rstrip())


def discover_radio(address, interface):
    detail = ""
    try:
        with board_session(address, interface, {"radio_only": True}) as process:
            timer = threading.Timer(18, process.terminate)
            timer.start()
            try:
                for line in process.stdout:
                    try:
                        event = json.loads(line)
                    except ValueError:
                        detail = line.strip()[:240]
                        continue
                    if not isinstance(event, dict):
                        continue
                    if event.get("phase") == "radio":
                        return event["settings"]
                    if event.get("phase") == "error":
                        detail = event["message"]
            finally:
                timer.cancel()
    except OSError as error:
        detail = str(error)
    raise RuntimeError(f"{address}: не удалось прочитать настройки роя по SSH. {detail}".rstrip())


class Flight:
    def __init__(self):
        self.lock = threading.Lock()
        self.active = False
        self.last_view = 0.0
        self.stop = threading.Event()
        self.info = {"phase": "idle", "message": "Готов к настройке", "marker": None}
        self.run_id = 0
        self.events = []
        self.layout = []
        self.operation = "idle"
        self.radio_log = deque(maxlen=250)
        self.radio_count = 0
        self.detection = None
        self.detector_ip = None
        self.log_path = None
        self.log_lock = threading.Lock()

    def log_line(self, text):
        path = self.log_path
        if path is None:
            return
        try:
            with self.log_lock, path.open("a", encoding="utf-8") as file:
                file.write(f"{time.strftime('%Y-%m-%d %H:%M:%S')} {text}\n")
        except OSError:
            pass

    def open_log(self, operation):
        try:
            LOG_DIR.mkdir(parents=True, exist_ok=True)
            stamp = time.strftime("%Y%m%d-%H%M%S")
            self.log_path = LOG_DIR / f"{stamp}-{operation}-{self.run_id}.log"
            self.log_line(f"operation={operation} run={self.run_id}")
        except OSError:
            self.log_path = None

    def snapshot(self):
        with self.lock:
            self.last_view = time.monotonic()
            return {
                "active": self.active, "run": self.run_id, "events": self.events[:],
                "layout": self.layout, "operation": self.operation,
                "radio_log": list(self.radio_log), "radio_count": self.radio_count, **self.info,
                "detection": self.detection if self.active else None,
                "detector_ip": self.detector_ip if self.operation == "detect" else None,
            }

    def start(self, address, interface, config, layout, wing_ip=None):
        with self.lock:
            if self.active:
                raise RuntimeError("Ведущий уже выполняет проверку или полёт.")
            self.active = True
            self.last_view = time.monotonic()
            self.stop.clear()
            self.run_id += 1
            self.open_log("flight")
            self.events = []
            self.layout = [] if config["check_only"] else layout
            self.operation = "check" if config["check_only"] else "flight"
            self.detection = None
            self.info = {"phase": "connect", "message": "Подключаюсь к ведущему по SSH.", "marker": None}
            self.running = {0, 1} if wing_ip else {0}
            config["slot"] = 0
            if wing_ip:
                threading.Thread(
                    target=self.prepare_group, args=(address, wing_ip, interface, config, layout), daemon=True,
                ).start()
            else:
                threading.Thread(target=self.run, args=(address, interface, config), daemon=True).start()

    def start_listening(self, addresses, interface):
        with self.lock:
            if self.active:
                raise RuntimeError("Уже выполняется полёт, проверка или прослушивание.")
            self.active = True
            self.operation = "listen"
            self.detection = None
            self.open_log("listen")
            self.layout = []
            self.events = []
            self.last_view = time.monotonic()
            self.stop.clear()
            self.info = {"phase": "connect", "message": "Подключаю чат ESP-NOW по SSH.", "marker": None}
            self.running = set(range(len(addresses)))
            for slot, address in enumerate(addresses):
                config = {"listen_only": True, "slot": slot}
                threading.Thread(target=self.run, args=(address, interface, config), daemon=True).start()

    def stop_listening(self):
        with self.lock:
            if self.active and self.operation == "listen":
                self.stop.set()

    def start_detection(self, address, interface):
        with self.lock:
            if self.active:
                if self.operation == "detect" and self.detector_ip == address and not self.stop.is_set():
                    return
                raise RuntimeError("Сначала завершите текущую проверку или полёт.")
            self.active = True
            self.operation = "detect"
            self.detector_ip = address
            self.open_log("detect")
            self.detection = None
            self.last_view = time.monotonic()
            self.stop.clear()
            self.layout = []
            self.events = []
            self.running = {0}
            self.info = {"phase": "connect", "message": "Подключаю детекцию ведущего.", "marker": None}
            threading.Thread(
                target=self.run, args=(address, interface, {"slot": 0, "detect_only": True}), daemon=True,
            ).start()

    def stop_detection(self):
        with self.lock:
            if self.active and self.operation == "detect":
                self.stop.set()

    def set_detection(self, address, update):
        with self.lock:
            self.detection = {
                "ip": address, "present": update["present"] is True,
                "area": update["area"], "color": update["color"],
            }

    def add_radio_event(self, message):
        with self.lock:
            self.radio_count += 1
            self.log_line(
                f"radio {message.get('direction')} board={message.get('board')} "
                f"peer={message.get('peer')} {message.get('message')} [{message.get('delivery')}]",
            )
            self.radio_log.append({
                "id": self.radio_count, "time": time.strftime("%H:%M:%S"),
                **{key: message.get(key) for key in ("direction", "message", "board", "peer", "delivery")},
            })

    def prepare_group(self, address, wing_ip, interface, config, layout):
        self.set_info("check", "Читаю параметры ESP-NOW обоих бортов по SSH.")
        try:
            with ThreadPoolExecutor(max_workers=2) as pool:
                leader, follower = pool.map(lambda ip: discover_radio(ip, interface), (address, wing_ip))
            own, peer = leader["drone_id"], follower["drone_id"]
            net, peer_net = leader["network_id"], follower["network_id"]
            channel, peer_channel = leader["espnow_channel"], follower["espnow_channel"]
            if net != SWARM_NETWORK_ID or peer_net != SWARM_NETWORK_ID:
                raise ValueError(f"У обоих бортов SWARM_NETWORK_ID должен быть 11. Сейчас {net} и {peer_net}.")
            if not (1 <= own <= 255 and 1 <= peer <= 255 and own != peer):
                raise ValueError(f"Индивидуальные SWARM_ID должны различаться. Сейчас {own} и {peer}.")
            if not (1 <= channel <= 13 and channel == peer_channel):
                raise ValueError(f"У обоих бортов должен быть один канал ESP-NOW. Сейчас {channel} и {peer_channel}.")
            if self.stop.is_set() or time.monotonic() - self.last_view > 5:
                raise ValueError("Запуск отменён до подключения бортов.")
        except (RuntimeError, ValueError, TypeError, KeyError) as error:
            self.set_info("error", str(error))
            with self.lock:
                self.running.clear()
                self.active = False
            return

        config.update(radio_id=own, peer_id=peer, radio_channel=channel,
                      peer_start=layout[1]["marker"], session=secrets.token_hex(6))
        wing = {**config, "slot": 1, "start": layout[1]["marker"], "radio_id": peer, "peer_id": own}
        threading.Thread(target=self.run, args=(wing_ip, interface, wing), daemon=True).start()
        self.run(address, interface, config)

    def hold_connection(self, process):
        while process.poll() is None:
            command = "land" if self.stop.is_set() or time.monotonic() - self.last_view > 5 else "ping"
            try:
                process.stdin.write(command + "\n")
                process.stdin.flush()
            except (OSError, ValueError):
                return
            if command == "land":
                return
            self.stop.wait(0.7)

    def set_info(self, phase, message, marker=None, *, slot=0, arrived=False, color=None):
        with self.lock:
            event = {"phase": phase, "message": message, "marker": marker}
            self.log_line(f"slot={slot} phase={phase} marker={marker} arrived={arrived} {message}")
            if self.operation == "flight" and slot == 0 and phase in ("takeoff", "search", "land", "error"):
                self.detection = None
            if phase != "trail":
                self.info = event
            self.events.append({**event, "slot": slot, "arrived": arrived, "color": color})
            if phase == "error":
                self.stop.set()

    def run(self, address, interface, config):
        detail = ""
        slot = config["slot"]
        last_phase = None
        self.log_line(f"slot={slot} config={json.dumps(config, ensure_ascii=False)}")
        try:
            with board_session(address, interface, config) as process:
                threading.Thread(target=self.hold_connection, args=(process,), daemon=True).start()
                for line in process.stdout:
                    try:
                        update = json.loads(line)
                        if update["phase"] == "radio_log":
                            self.add_radio_event(update)
                            continue
                        if update["phase"] == "detection":
                            self.set_detection(address, update)
                            continue
                        last_phase = update["phase"]
                        event_slot = update.get("virtual_slot", slot) if slot == 0 else slot
                        self.set_info(
                            last_phase, str(update["message"])[:400], update.get("marker"),
                            slot=event_slot, arrived=update.get("arrived") is True,
                            color=update.get("color"),
                        )
                    except (ValueError, KeyError, TypeError):
                        if line.strip():
                            detail = line.strip()[:240]
                            self.log_line(f"slot={slot} raw: {line.strip()[:400]}")
            self.log_line(f"slot={slot} session ended last_phase={last_phase}")
            if last_phase not in FINAL_STATES:
                self.set_info("error", f"Дрон {slot + 1:02d}: сеанс завершился без подтверждения. " + detail, slot=slot)
        except (OSError, ValueError, subprocess.SubprocessError) as error:
            self.set_info("error", f"Дрон {slot + 1:02d}: ошибка подключения: {error}", slot=slot)
        finally:
            with self.lock:
                self.running.discard(slot)
                self.active = bool(self.running)
