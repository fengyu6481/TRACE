"""Local HTTP bridge for the TRACE dashboard."""
import argparse
import fcntl
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import logging
from pathlib import Path
import signal
import threading
from urllib.parse import parse_qs, urlsplit

import rclpy

from robot_search import RobotSearch, load_layout
from search import COLORS, EvidenceStore, SearchManager
from telemetry import Telemetry


HERE = Path(__file__).resolve().parent
FILES = {
    "/": ("index.html", "text/html; charset=utf-8"),
    "/dashboard.css": ("dashboard.css", "text/css; charset=utf-8"),
    "/dashboard.js": ("dashboard.js", "application/javascript; charset=utf-8"),
}
FAULT = Path("/home/ubuntu/ros2_ws/src/trace/data/localization_fault.json")


class Dashboard:
    def __init__(self, telemetry, store, search, layout, unavailable=None):
        self.telemetry = telemetry
        self.store = store
        self.search = search
        self.layout = layout
        self.unavailable = unavailable

    def telemetry_state(self):
        state = self.telemetry.snapshot()
        grid = state["map"]
        match = (grid and grid["frame"] == "map" and self.layout
                 and grid["revision"] == self.layout["grid_revision"])
        if grid:
            state["map"] = dict(grid, version=self.layout["map_version"] if match else None)
        return state

    def activity_state(self):
        task, reasons = self.search.start_snapshot()
        if self.unavailable and self.search.adapter is None:
            reasons["red"] = self.unavailable
        return dict(task=task, reasons=reasons,
                    memories={color: self.store.latest(color) for color in COLORS},
                    regions=self.layout.get("map_regions", {}) if self.layout else {})


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        if args and isinstance(args[0], str) and args[0].startswith("POST "):
            super().log_message(fmt, *args)

    @property
    def app(self):
        return self.server.dashboard

    def send(self, body, content_type, status=200, cache="no-store"):
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", cache)
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Content-Security-Policy",
                         "default-src 'self'; img-src 'self' blob:; frame-ancestors 'none'")
        self.end_headers()
        if body:
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass

    def json(self, value, status=200):
        self.send(json.dumps(value, ensure_ascii=False).encode(), "application/json; charset=utf-8", status)

    def do_GET(self):
        request = urlsplit(self.path)
        path = request.path
        if path in FILES:
            filename, content_type = FILES[path]
            return self.send((HERE / filename).read_bytes(), content_type)
        if path == "/favicon.ico":
            return self.send(b"", "image/x-icon", HTTPStatus.NO_CONTENT)
        if path == "/api/telemetry":
            return self.json(self.app.telemetry_state())
        if path == "/api/activity":
            return self.json(self.app.activity_state())
        if path == "/api/camera.jpg":
            frame = self.app.telemetry.camera
            if frame:
                return self.send(frame[0], "image/jpeg")
        if path == "/api/map.png":
            grid = self.app.telemetry.map_data
            revision = parse_qs(request.query).get("v", [None])[0]
            if grid and grid[0]["revision"] == revision:
                return self.send(grid[1], "image/png", cache="private, max-age=86400, immutable")
        if path.startswith("/api/evidence/"):
            key = path.removeprefix("/api/evidence/")
            if len(key) == 32 and all(c in "0123456789abcdef" for c in key):
                image = self.app.store.photo(key)
                if image:
                    return self.send(image, "image/jpeg")
        self.json({"error": "记录暂不可用"}, 404)

    def do_POST(self):
        host = self.headers.get("Host")
        port = self.server.server_port
        local_hosts = (f"localhost:{port}", f"127.0.0.1:{port}")
        if host not in local_hosts or self.headers.get("Origin") != "http://" + host:
            return self.json({"error": "仅接受展示页发起的本地操作"}, 403)
        if self.headers.get_content_type() != "application/json":
            return self.json({"error": "需要 JSON 请求"}, 415)
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= 2048:
                raise ValueError
            self.connection.settimeout(3)
            body = json.loads(self.rfile.read(length))
            if not isinstance(body, dict):
                raise ValueError
        except (OSError, ValueError):
            return self.json({"error": "请求格式无效"}, 400)
        if self.path == "/api/tasks":
            target = body.get("target")
            if target not in COLORS:
                return self.json({"error": "目标无效"}, 400)
            try:
                task = self.app.search.start(target)
            except ValueError as error:
                return self.json({"error": str(error)}, 409)
            return self.json(task, HTTPStatus.ACCEPTED)
        if self.path == "/api/tasks/cancel":
            if self.app.search.cancel(body.get("id")):
                return self.json({"status": "cancelling"}, HTTPStatus.ACCEPTED)
            return self.json({"error": "该任务已结束或不存在"}, 409)
        return self.json({"error": "请求路径无效"}, 404)


def main():
    cli = argparse.ArgumentParser()
    cli.add_argument("--port", type=int, default=8765)
    cli.add_argument("--db", type=Path, default=HERE.parent / "data/trace_dashboard.sqlite3")
    cli.add_argument("--layout", type=Path)
    cli.add_argument("--onsite-search", action="store_true", help="enable qualified, supervised color-block search")
    cli.add_argument("--timeout", type=int, default=300)
    args = cli.parse_args()
    if args.onsite_search and not args.layout:
        cli.error("--onsite-search requires --layout")
    if not 0 < args.timeout <= 300:
        cli.error("--timeout must be within (0, 300]")
    layout = load_layout(args.layout) if args.layout else None
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    args.db.parent.mkdir(parents=True, exist_ok=True)
    with ThreadingHTTPServer(("127.0.0.1", args.port), Handler) as server, \
            args.db.with_suffix(".lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        store = EvidenceStore(args.db)
        rclpy.init()
        telemetry = Telemetry(FAULT, with_capture=args.onsite_search)
        adapter = None
        unavailable = None
        if args.onsite_search:
            try:
                adapter = RobotSearch(telemetry, layout, args.layout.resolve().parent,
                                      HERE.parent / "data/nav_baseline_1115")
            except (OSError, ValueError, KeyError, ImportError) as error:
                logging.error("Search unavailable: %s", error)
                unavailable = "等待地图、观察点与 RGB-D 标定验收"
        search = SearchManager(store, adapter, args.timeout)
        server.dashboard = Dashboard(telemetry, store, search, layout, unavailable)
        ros = threading.Thread(target=rclpy.spin, args=(telemetry,), daemon=True)
        ros.start()
        def shut_down(*_):
            threading.Thread(target=server.shutdown, daemon=True).start()
        signal.signal(signal.SIGINT, shut_down)
        signal.signal(signal.SIGTERM, shut_down)
        logging.info("TRACE dashboard at http://localhost:%s", server.server_port)
        try:
            server.serve_forever()
        finally:
            search.shutdown()
            rclpy.try_shutdown()
            ros.join()
            telemetry.destroy_node()


if __name__ == "__main__":
    main()
