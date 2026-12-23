"""The live loop: frames -> detections -> tracks -> zone counts -> policy -> board.

The PC side is deliberately the *unsafe* half: if it crashes, hangs or loses the
camera, it just stops sending, and the board falls back to its fixed-time cycle
after HEARTBEAT_TIMEOUT. Nothing here can make the board show an unsafe signal.
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field
from typing import Callable, Iterable

import numpy as np

from .config import Junction
from .link import BoardLink
from .protocol import Status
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
    wrong_board: int = 0  # decisions skipped because the board has phases the config does not
    frozen: int = 0  # frames identical to the one before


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
        self._now = 0.0

    @property
    def signal(self) -> Status | None:
        """What the board shows, or None if it has not said so recently."""
        s = self.link.last_status
        return s if s and self.link.board_alive(self._now) and 0 <= s.phase < self.junction.num_phases else None

    def on_frame(self, frame, now: float) -> None:
        """`now` is when the frame was taken, not when detection finished."""
        boxes = self.detector(frame)
        tracks = self.tracker.update(boxes)
        self.waiting, self.arrivals = self.counter.update(tracks, now)
        self._last_frame_at = now
        self.stats.frames += 1

    def step(self, now: float) -> int | None:
        """Called often (every frame or every tick). Returns the phase requested, if any."""
        self._now = now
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
        if self.stats.wrong_board >= 2 or not 0 <= status.phase < self.junction.num_phases:
            # The sketch was built with a larger NUM_PHASES. Say nothing, so that it
            # runs fixed-time instead of being steered with the wrong phase plan. The
            # second time is final; a single one could be a corrupted line.
            self.stats.wrong_board += 1
            if self.stats.wrong_board == 2:
                print(f"The board has more phases than the config: flash the sketch with "
                      f"NUM_PHASES={self.junction.num_phases}. Not steering it.")
            return None
        elapsed = status.elapsed_ms / 1000 + now - self.link.last_status_at
        obs = Observation(now, self.waiting, self.arrivals, status.phase, status.interval, elapsed)
        want = self.policy.decide(obs)
        self.stats.decisions += 1
        if want is None:
            self.link.heartbeat()
            return None
        self.link.request(want)
        self.stats.requests[want] = self.stats.requests.get(want, 0) + 1
        return want


def run_video(controller: Controller, frames: Iterable, fps: float, on_tick: Callable[[int], None] | None = None,
              show: Callable[[object, Controller], bool] | None = None) -> LoopStats:
    """Drive the controller from a frame source using the video's own clock
    (frame index / fps), so a recorded clip replays the same way every time.
    `on_tick(ms)` lets a simulated board advance in step. Not for a real board,
    which runs in real time: use run_live with a PacedClip."""
    for i, frame in enumerate(frames):
        now = i / fps
        controller.on_frame(frame, now)
        controller.step(now)
        if on_tick:
            # Whole ms that add up to the video's time, however long it is.
            on_tick(round((i + 1) * 1000 / fps) - round(i * 1000 / fps))
        if show and not show(frame, controller):
            break
    return controller.stats


class EndOfVideo(Exception):
    """Raised by a frame reader when there is nothing more to read."""


class PacedClip:
    """Plays a cv2.VideoCapture file in real time for run_live: waits when reading is
    ahead of the clock and skips frames when detection is too slow to keep up."""

    def __init__(self, cap, fps: float, clock: Callable[[], float] = time.monotonic,
                 sleep: Callable[[float], None] = time.sleep):
        self.cap, self.fps, self.clock, self.sleep = cap, fps, clock, sleep
        self.start: float | None = None
        self.index = 0

    def __call__(self):
        if self.start is None:
            self.start = self.clock()
        late = self.clock() - self.start - self.index / self.fps
        if late < 0:
            self.sleep(-late)
        for _ in range(int(late * self.fps)):
            if not self.cap.grab():
                raise EndOfVideo
            self.index += 1
        ok, frame = self.cap.read()
        if not ok:
            raise EndOfVideo
        self.index += 1
        return frame


def run_live(controller: Controller, read_frame: Callable[[], object | None],
             show: Callable[[object, Controller], bool] | None = None, on_tick: Callable[[int], None] | None = None,
             clock: Callable[[], float] = time.monotonic, sleep: Callable[[float], None] = time.sleep) -> LoopStats:
    """Real time. Ends on EndOfVideo, Ctrl-C, or when `show` returns False.

    A failed read (None) keeps the loop going. So does a frame identical to the one
    before it: sensor noise makes that unlikely from a working webcam, so it is taken
    as a frozen stream. (Compressed video of a still scene can do it too; the result is
    then fixed-time control, which is safe.) Neither counts as fresh camera data, so
    requests stop after max_frame_age and the board falls back. A read that blocks has the same effect: nothing is sent.
    `on_tick(ms)` gives a simulated board the real time that has passed."""
    t0 = clock()
    ticked = 0  # ms given to on_tick so far
    last = None
    try:
        while True:
            frame = read_frame()
            now = clock() - t0
            if frame is None:
                sleep(0.05)
            elif last is not None and np.array_equal(frame, last):
                controller.stats.frozen += 1
            else:
                last = frame.copy()
                controller.on_frame(frame, now)
            now = clock() - t0  # detection takes time too
            if on_tick:
                ms = int(now * 1000)
                on_tick(ms - ticked)
                ticked = ms
            controller.step(now)
            if show and last is not None and not show(last, controller):
                break
    except (EndOfVideo, KeyboardInterrupt):
        pass
    return controller.stats
