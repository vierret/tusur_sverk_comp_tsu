"""Локальный монитор телеметрии. HTTP обслуживает только чтение."""
import json
import time
from dataclasses import asdict
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit

from .mission import Telemetry

ASSETS = Path(__file__).with_name("web")
STATIC = {
    "/": ("index.html", "text/html; charset=utf-8"),
    "/app.css": ("app.css", "text/css; charset=utf-8"),
    "/app.js": ("app.js", "application/javascript; charset=utf-8"),
}


def serve(frames: tuple[Telemetry, ...], port: int, speed: float) -> None:
    data = tuple(json.dumps(asdict(frame), ensure_ascii=False).encode() for frame in frames)

    class Monitor(BaseHTTPRequestHandler):
        def do_GET(self):
            path = urlsplit(self.path).path
            if path == "/telemetry":
                tick = min(int((time.monotonic() - start) * speed), len(data) - 1)
                content, media = data[tick], "application/json; charset=utf-8"
            elif path in STATIC:
                file, media = STATIC[path]
                content = (ASSETS / file).read_bytes()
            else:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Content-Type", media)
            self.send_header("Content-Length", str(len(content)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(content)

        def log_request(self, code="-", size="-"):
            if urlsplit(self.path).path != "/telemetry":
                super().log_request(code, size)

    with ThreadingHTTPServer(("127.0.0.1", port), Monitor) as server:
        print(f"Монитор симуляции http://127.0.0.1:{server.server_port}", flush=True)
        start = time.monotonic()
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
