"""Local web panel, drone availability checks and flight controls."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from functools import partial
from http.client import HTTPConnection, HTTPException
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
import ipaddress
import json
from pathlib import Path
import socket
import sys
import time
import webbrowser
from flight import Flight, detector_on_board, flight_options
from detector_profile import validate_profile

WEB_ROOT = Path(__file__).resolve().parent / "dist"
LAN = tuple(map(ipaddress.ip_network, ("10.0.0.0/8", "172.16.0.0/12", "192.168.0.0/16")))
# Darwin exposes IP_BOUND_IF in netinet/in.h even when Python omits the constant.
IP_BOUND_IF = getattr(socket, "IP_BOUND_IF", 25)
CAMERA_SNAPSHOT = "/snapshot?topic=/camera_1/image_raw&width=640&height=480&quality=80"
MAX_CAMERA_BYTES = 2 * 1024 * 1024


def lan_address(ip):
    try:
        address = ipaddress.IPv4Address(ip)
        if not any(address in network for network in LAN):
            raise ValueError
    except (ValueError, TypeError):
        return None
    return str(address)


class DroneConnection(HTTPConnection):
    def __init__(self, address, port, timeout, interface_index):
        super().__init__(address, port, timeout=timeout)
        self.interface_index = interface_index

    def connect(self):
        if self.interface_index is None:
            super().connect()
        else:
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.sock.settimeout(self.timeout)
            self.sock.setsockopt(socket.IPPROTO_IP, IP_BOUND_IF, self.interface_index)
            self.sock.connect((self.host, self.port))


def probe(ip, interface_index=None):
    address = lan_address(ip)
    if not address:
        return {"state": "invalid"}

    connection = DroneConnection(address, 80, 1.5, interface_index)
    started = time.monotonic()
    connected = False
    try:
        connection.connect()
        connected = True
        connection.request("GET", "/", headers={"Connection": "close"})
        with connection.getresponse() as response:
            return {
                "state": "online",
                "http": response.status,
                "ms": round((time.monotonic() - started) * 1000),
            }
    except PermissionError:
        return {"state": "restricted"}
    except (OSError, HTTPException):
        return {"state": "tcp_only" if connected else "offline"}
    finally:
        connection.close()


class Handler(SimpleHTTPRequestHandler):
    def list_directory(self, path):
        self.send_error(404)

    def log_request(self, code="-", size="-"):
        if not getattr(self, "quiet_request", False):
            super().log_request(code, size)

    def send_json(self, status, data):
        body = json.dumps(data).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_POST(self):
        if self.path not in {"/api/status", "/api/flight", "/api/detector", "/api/camera"}:
            self.send_json(404, {"error": "unknown endpoint"})
            return
        port = self.server.server_port
        host = self.headers.get("Host")
        origin = self.headers.get("Origin")
        if host not in {f"127.0.0.1:{port}", f"localhost:{port}"} or (
            origin is not None and origin != f"http://{host}"
        ):
            self.send_json(403, {"error": "local access only"})
            return
        try:
            if self.headers.get_content_type() != "application/json":
                raise ValueError
            size = int(self.headers.get("Content-Length", "0"))
            if not 0 < size <= 1024:
                raise ValueError
            data = json.loads(self.rfile.read(size))
            if not isinstance(data, dict):
                raise ValueError
        except (ValueError, UnicodeError):
            self.send_json(400, {"error": "expected a JSON object"})
            return

        if self.path == "/api/flight":
            self.handle_flight(data)
            return

        if self.path == "/api/detector":
            self.handle_detector(data)
            return

        if self.path == "/api/camera":
            self.handle_camera(data)
            return

        ips = data.get("ips")
        if not isinstance(ips, list) or len(ips) > 3 or not all(isinstance(ip, str) for ip in ips):
            self.send_json(400, {"error": "expected up to three IPv4 addresses"})
            return
        with ThreadPoolExecutor(max_workers=3) as pool:
            check = partial(probe, interface_index=self.server.drone_interface_index)
            self.send_json(200, {"results": dict(zip(ips, pool.map(check, ips)))})

    def handle_flight(self, data):
        flight = self.server.flight
        action = data.get("action")
        self.quiet_request = action == "status"
        if action == "land":
            flight.stop.set()
        elif action == "stop_detect":
            flight.stop_detection()
        elif action == "detect":
            address = lan_address(data["ip"]) if isinstance(data.get("ip"), str) else None
            if not address:
                self.send_json(400, {"message": "Укажите IP физического ведущего."})
                return
            try:
                flight.start_detection(address, self.server.drone_interface)
            except RuntimeError as error:
                self.send_json(409, {"message": str(error)})
                return
        elif action == "stop_listen":
            flight.stop_listening()
        elif action == "listen":
            raw_ips = data.get("ips")
            if not isinstance(raw_ips, list) or not 1 <= len(raw_ips) <= 3:
                self.send_json(400, {"message": "Укажите IP физических дронов."})
                return
            ips = [lan_address(ip) if isinstance(ip, str) else None for ip in raw_ips]
            if not all(ips) or len(set(ips)) != len(ips):
                self.send_json(400, {"message": "Проверьте IP физических дронов."})
                return
            try:
                flight.start_listening(ips, self.server.drone_interface)
            except RuntimeError as error:
                self.send_json(409, {"message": str(error)})
                return
        elif action in ("check", "start"):
            try:
                address = lan_address(data["ip"]) if isinstance(data.get("ip"), str) else None
                if not address:
                    raise ValueError("Проверьте IP ведущего.")
                if action == "start" and data.get("confirmed") is not True:
                    raise ValueError("Подтвердите готовность полигона к взлёту.")
                config = flight_options(data)
                if config["start"] in config["blocked"]:
                    raise ValueError("Стартовая метка занята другим бортом.")
                layout = data.get("layout")
                if (
                    not isinstance(layout, list) or len(layout) != 3 or
                    any(
                        not isinstance(drone, dict) or type(drone.get("marker")) is not int or
                        not 0 <= drone["marker"] <= 15 or type(drone.get("real")) is not bool
                        for drone in layout
                    ) or len({drone["marker"] for drone in layout}) != 3 or
                    layout[0] != {"marker": config["start"], "real": True}
                ):
                    raise ValueError("Укажите стартовые метки трёх дронов на TUSUR.")
                if layout[2]["real"] and not layout[1]["real"]:
                    raise ValueError("Для трёх физических бортов дрон 02 тоже должен быть физическим.")
                follower_ips = []
                for slot, key in enumerate(("wing_ip", "third_ip"), 1):
                    if layout[slot]["real"]:
                        ip = data.get(key)
                        follower_ip = lan_address(ip) if isinstance(ip, str) else None
                        if not follower_ip or follower_ip == address or follower_ip in follower_ips:
                            raise ValueError(f"Укажите отдельный IP для дрона {slot + 1:02d}.")
                        follower_ips.append(follower_ip)
                config["blocked"] = [drone["marker"] for drone in layout[1:] if drone["real"]]
                flight.start(address, self.server.drone_interface, config, layout, follower_ips)
            except ValueError as error:
                self.send_json(400, {"message": str(error)})
                return
            except RuntimeError as error:
                self.send_json(409, {"message": str(error)})
                return
        elif action != "status":
            self.send_json(400, {"message": "Неизвестная команда полёта."})
            return
        self.send_json(200, flight.snapshot())

    def handle_detector(self, data):
        address = lan_address(data["ip"]) if isinstance(data.get("ip"), str) else None
        action = data.get("action")
        try:
            if not address or action not in ("load", "save"):
                raise ValueError("Укажите IP ведущего и действие с профилем детекции.")
            request = {"action": action}
            if action == "save":
                request["profile"] = validate_profile(data.get("profile"))
        except ValueError as error:
            self.send_json(400, {"message": str(error)})
            return

        try:
            result = detector_on_board(address, self.server.drone_interface, request)
        except (OSError, RuntimeError) as error:
            self.send_json(502, {"message": str(error)})
            return
        self.send_json(200, result)

    def handle_camera(self, data):
        ip = data.get("ip")
        address = lan_address(ip) if isinstance(ip, str) else None
        if not address:
            self.send_json(400, {"message": "Укажите IP физического ведущего."})
            return

        connection = DroneConnection(address, 8080, 3.0, self.server.drone_interface_index)
        try:
            connection.request("GET", CAMERA_SNAPSHOT, headers={"Connection": "close"})
            with connection.getresponse() as response:
                content_type = response.headers.get_content_type()
                if response.status != 200 or content_type not in {"image/jpeg", "image/png"}:
                    self.send_json(502, {"message": "Видеосервер ведущего не вернул изображение."})
                    return
                frame = response.read(MAX_CAMERA_BYTES + 1)
        except (OSError, HTTPException):
            self.send_json(502, {"message": "Камера ведущего не ответила. Проверьте подключение борта."})
            return
        finally:
            connection.close()

        if not frame or len(frame) > MAX_CAMERA_BYTES:
            self.send_json(502, {"message": "Получен пустой или слишком большой кадр."})
            return

        self.quiet_request = True
        self.send_response(200)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(frame)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        try:
            self.wfile.write(frame)
        except (BrokenPipeError, ConnectionResetError):
            pass



def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--open", action="store_true", help="open the panel in a browser")
    parser.add_argument("--interface", help="macOS interface for drone checks, for example en0")
    args = parser.parse_args()
    interface_index = None
    if args.interface:
        if sys.platform != "darwin":
            parser.error("--interface is supported on macOS")
        try:
            interface_index = socket.if_nametoindex(args.interface)
        except OSError:
            parser.error(f"unknown interface: {args.interface}")
    handler = partial(Handler, directory=WEB_ROOT)
    with ThreadingHTTPServer(("127.0.0.1", args.port), handler) as server:
        server.drone_interface_index = interface_index
        server.drone_interface = args.interface
        server.flight = Flight()
        url = f"http://127.0.0.1:{server.server_port}/"
        print(f"Змейка · {url}", flush=True)
        if args.open:
            webbrowser.open(url)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            server.flight.stop.set()


if __name__ == "__main__":
    main()
