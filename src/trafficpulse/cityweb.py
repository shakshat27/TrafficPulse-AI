"""Live view of two identical cities in the browser: one with the safety boards, one without."""

from __future__ import annotations

import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from .city import CONTROLLERS, MOVES, City

PAGE = Path(__file__).with_name("web") / "city.html"


class Show:
    def __init__(self, controller: str = "pressure", demand: float = 1.2, speed: float = 8.0, seed: int = 1):
        self.lock = threading.Lock()
        self.controller, self.demand, self.speed, self.seed = controller, demand, speed, seed
        self.reset()

    def reset(self) -> None:
        self.cities = {k: City(demand=self.demand, seed=self.seed, guarded=k == "with") for k in ("with", "without")}
        self._pick(self.controller)

    def _pick(self, name: str) -> None:
        self.controller = name
        self.ctl = {k: CONTROLLERS[name]() for k in self.cities}

    def step(self) -> None:
        with self.lock:
            for k, c in self.cities.items():
                c.step(self.ctl[k].decide(c.view()))

    def change(self, d: dict) -> None:
        with self.lock:
            if d.get("controller") in CONTROLLERS:
                self._pick(d["controller"])
            if isinstance(d.get("demand"), (int, float)) and 0.1 <= d["demand"] <= 4:
                self.demand = float(d["demand"])
                for c in self.cities.values():
                    c.demand = self.demand
            if isinstance(d.get("speed"), (int, float)) and 0 <= d["speed"] <= 60:
                self.speed = float(d["speed"])
            if d.get("reset"):
                self.reset()

    def state(self) -> dict:
        with self.lock:
            out = {"controller": self.controller, "demand": self.demand, "speed": self.speed,
                   "controllers": {k: v.name for k, v in CONTROLLERS.items()}, "cities": {}}
            for k, c in self.cities.items():
                roads = []
                for when, car in c.roads:
                    j, h = car.route[car.at]
                    roads.append([j, h, round(1 - (when - c.t) / c.drive_time, 3)])
                out["cities"][k] = {
                    "t": c.t, "cols": c.cols, "rows": c.rows, "lamps": [c.lamps(j) for j in range(len(c.queues))],
                    "queues": [[len(q[h]) for h in MOVES] for q in c.queues], "roads": roads, "conflicts": c.conflicts,
                    "held": c.blocked, "waiting": c.waiting, "delay": round(c.mean_delay, 1), "finished": c.finished}
            return out


def handler(show: Show, origins: set[str]):
    class H(BaseHTTPRequestHandler):
        def _send(self, code: int, body: bytes, kind: str) -> None:
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/":
                self._send(200, PAGE.read_bytes(), "text/html; charset=utf-8")
            elif self.path == "/state":
                self._send(200, json.dumps(show.state()).encode(), "application/json")
            else:
                self._send(404, b"not found", "text/plain")

        def do_POST(self):
            origin = self.headers.get("Origin")
            size = int(self.headers.get("Content-Length") or 0)
            if self.path != "/set" or size > 1000 or (origin and origin not in origins):
                return self._send(403, b"refused", "text/plain")
            try:
                d = json.loads(self.rfile.read(size))
                assert isinstance(d, dict)
            except (ValueError, AssertionError):
                return self._send(400, b"bad request", "text/plain")
            show.change(d)
            self._send(200, b"{}", "application/json")

        def log_message(self, *a):
            pass

    return H


def serve(port: int = 8090, show: Show | None = None) -> ThreadingHTTPServer:
    """Starts the simulation thread and returns the server; the caller runs serve_forever()."""
    show = show or Show()
    srv = ThreadingHTTPServer(("127.0.0.1", port), handler(show, {f"http://127.0.0.1:{port}", f"http://localhost:{port}"}))
    srv.daemon_threads = True

    def clock():
        while True:
            if show.speed <= 0:
                time.sleep(0.1)
                continue
            began = time.monotonic()
            show.step()
            time.sleep(max(0.0, 1 / show.speed - (time.monotonic() - began)))

    threading.Thread(target=clock, daemon=True).start()
    return srv
