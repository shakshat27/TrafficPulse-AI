"""Camera-free end-to-end demo.

A synthetic "camera" renders queued vehicles as boxes inside the configured
zones. Those boxes go through the real tracker, zone counter, policy, serial
protocol and the simulated board (the firmware's rules). Queues discharge
when the board shows green for their phase, so the loop is closed.
"""

from __future__ import annotations

import random

from .config import Junction
from .link import BoardLink, SimulatedBoard
from .policies import Actuated, Policy
from .runtime import Controller, run_video
from .vision import Box


class SyntheticCamera:
    """Each zone holds a queue; vehicle i sits at slot i from the stop line
    (the zone's bottom edge), as a box whose anchor lies inside the zone."""

    def __init__(self, junction: Junction, board: SimulatedBoard, rates: list[float], fps: float, seed: int = 0):
        self.j = junction
        self.board = board
        self.rates = rates  # veh/s per zone
        self.dt = 1.0 / fps
        self.rng = random.Random(seed)
        self.queues = [0 for _ in junction.zones]
        self.discharge = [0.0 for _ in junction.zones]
        self.served = 0
        self.t = 0.0

    def frames(self, seconds: float):
        n = int(seconds / self.dt)
        for i in range(n):
            self._advance()
            yield i

    def _advance(self) -> None:
        lamps = self.board.seq.lamps()
        for zi, z in enumerate(self.j.zones):
            if self.rng.random() < self.rates[zi] * self.dt:
                self.queues[zi] += 1
            if lamps[z.phase] == "G" and self.board.seq.elapsed() >= 2000 and self.queues[zi]:
                self.discharge[zi] += self.dt / 2.0  # 2 s headway
                if self.discharge[zi] >= 1:
                    self.discharge[zi] -= 1
                    self.queues[zi] -= 1
                    self.served += 1
            else:
                self.discharge[zi] = 0.0
        self.t += self.dt

    def detect(self, _frame) -> list[Box]:
        boxes = []
        for zi, z in enumerate(self.j.zones):
            xs = [p[0] for p in z.polygon]
            ys = [p[1] for p in z.polygon]
            x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
            cx = (x0 + x1) / 2
            h = (y1 - y0) / 8
            for slot in range(min(self.queues[zi], 7)):  # the zone shows ~7 cars
                bottom = y1 - 0.01 - slot * h
                boxes.append(Box(cx - 0.05, bottom - h * 0.8, cx + 0.05, bottom, "car", 0.9))
        return boxes


def run(junction: Junction, minutes: float = 10, rates: list[float] | None = None, policy: Policy | None = None,
        fps: float = 5.0, seed: int = 0, verbose: bool = True) -> dict:
    board = SimulatedBoard(junction.num_phases)
    cam = SyntheticCamera(junction, board, rates or [0.12, 0.05][: len(junction.zones)] + [0.05] * (len(junction.zones) - 2), fps, seed)
    ctl = Controller(junction, cam.detect, policy or Actuated(), BoardLink(board))
    log = []
    last = [None]

    def tick(ms: int) -> None:
        board.advance(ms, step=ms)
        s = board.seq.status()
        key = (s["mode"], s["phase"], s["interval"])
        if key != last[0]:
            last[0] = key
            entry = (round(cam.t, 1), s["mode"], junction.phases[s["phase"]], s["interval"], list(cam.queues))
            log.append(entry)
            if verbose:
                mode = "adaptive" if s["mode"] == "A" else "FALLBACK"
                print(f"  t={entry[0]:>6.1f}s  {mode:<8}  {entry[2]:<12} {entry[3]}   queues {entry[4]}")

    stats = run_video(ctl, cam.frames(minutes * 60), fps, on_tick=tick)
    return {"served": cam.served, "left": sum(cam.queues), "changes": len(log), "stats": stats, "bad_lines": ctl.link.bad_lines}
