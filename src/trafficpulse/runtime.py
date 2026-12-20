"""The live loop: frames -> detections -> tracks -> zone counts -> policy -> board.

The PC side is deliberately the *unsafe* half: if it crashes, hangs or loses the
camera, it just stops sending, and the board falls back to its fixed-time cycle
after HEARTBEAT_TIMEOUT. Nothing here can make the board show an unsafe signal.
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field
from typing import Callable, Iterable

from .config import Junction
from .link import BoardLink
from .policies import Observation, Policy
from .vision import Box, Tracker, ZoneCounter

Detector = Callable[[object], list[Box]]


@dataclass
class LoopStats:
    frames: int = 0
    decisions: int = 0
    requests: dict[int, int] = field(default_factory=dict)
    camera_lost: int = 0
    board_silent: int = 0


@dataclass
class Controller:
    junction: Junction
    detector: Detector
    policy: Policy
    link: BoardLink
    decide_every: float = 1.0
    max_frame_age: float = 2.0  # stop requesting if frames are older than this
    tracker: Tracker = field(default_factory=Tracker)
    stats: LoopStats = field(default_factory=LoopStats)

    def __post_init__(self):
        self.counter = ZoneCounter(self.junction.zones, self.junction.num_phases)
        self.waiting = [0.0] * self.junction.num_phases
        self.arrivals = [0.0] * self.junction.num_phases
        self._next_decision = 0.0
        self._last_frame_at: float | None = None

    def on_frame(self, frame, now: float) -> None:
        boxes = self.detector(frame)
        tracks = self.tracker.update(boxes)
        self.waiting, self.arrivals = self.counter.update(tracks, now)
        self._last_frame_at = now
        self.stats.frames += 1

    def step(self, now: float) -> int | None:
        """Called often (every frame or every tick). Returns the phase requested, if any."""
        self.link.poll(now)
        if now < self._next_decision:
            return None
        self._next_decision = now + self.decide_every
        if self._last_frame_at is None or now - self._last_frame_at > self.max_frame_age:
            # No fresh camera data: say nothing. The board times out into fixed-time,
            # which is the right behaviour for a blind controller.
            self.stats.camera_lost += 1
            return None
        status = self.link.last_status
        if status is None or not self.link.board_alive(now):
            # We don't know the signal state; heartbeat so the board can answer,
            # but don't steer it blind.
            self.stats.board_silent += 1
            self.link.heartbeat()
            return None
        obs = Observation(now, self.waiting, self.arrivals, status.phase, status.interval, status.elapsed_ms / 1000)
        want = self.policy.decide(obs)
        self.stats.decisions += 1
        if want is None:
            self.link.heartbeat()
            return None
        self.link.request(want)
        self.stats.requests[want] = self.stats.requests.get(want, 0) + 1
        return want


def run_video(controller: Controller, frames: Iterable, fps: float, on_tick: Callable[[float], None] | None = None,
              show: Callable[[object, Controller], bool] | None = None) -> LoopStats:
    """Drive the controller from a frame source using the video's own clock
    (frame index / fps), so a recorded clip replays the same way every time.
    `on_tick(ms)` lets a simulated board advance in step."""
    dt = 1.0 / fps
    now = 0.0
    for frame in frames:
        controller.on_frame(frame, now)
        controller.step(now)
        if on_tick:
            on_tick(int(dt * 1000))
        if show and not show(frame, controller):
            break
        now += dt
    return controller.stats


def run_live(controller: Controller, read_frame: Callable[[], object | None],
             show: Callable[[object, Controller], bool] | None = None) -> LoopStats:
    """Real time. A failed read keeps the loop going (and the heartbeats stop
    after max_frame_age, letting the board fall back)."""
    t0 = time.monotonic()
    while True:
        frame = read_frame()
        now = time.monotonic() - t0
        if frame is not None:
            controller.on_frame(frame, now)
        controller.step(now)
        if show and frame is not None and not show(frame, controller):
            break
        if frame is None:
            time.sleep(0.05)
    return controller.stats
