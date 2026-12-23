"""The live and clip paths of `trafficpulse run`, with fake cameras, ports and clocks."""

import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from typer.testing import CliRunner

from trafficpulse import config, protocol
from trafficpulse.link import BoardLink, SimulatedBoard
from trafficpulse.policies import Actuated
from trafficpulse.runtime import Controller, EndOfVideo, PacedClip, run_live, run_video
from trafficpulse.vision import Box

ROOT = Path(__file__).resolve().parents[1]
J = config.load(ROOT / "config" / "two-way.json")
CAR_0, CAR_1 = Box(0.2, 0.8, 0.3, 0.9, "car", 0.9), Box(0.7, 0.8, 0.8, 0.9, "car", 0.9)


class Clock:
    t = 100.0

    def __call__(self):
        return self.t

    def sleep(self, s):
        self.t += s


class Rig:
    """A controller, a simulated board and a camera, all on one fake clock."""

    def __init__(self, detect=lambda f: [CAR_0], detect_s=0.0, policy=None):
        self.clock = Clock()
        self.board = SimulatedBoard(2)
        self.modes = []  # (seconds, mode) after each step of the board
        self.n = 0

        def detector(frame):
            self.clock.sleep(detect_s)
            return detect(frame)

        self.ctl = Controller(J, detector, policy or Actuated(), BoardLink(self.board))

    def frame(self):  # a new, different frame each time
        self.n += 1
        return np.full((4, 4, 3), self.n % 251, np.uint8)

    def tick(self, ms):
        while ms > 0:
            self.board.step(min(ms, 100))
            self.modes.append((self.board.seq.now / 1000, self.board.seq.mode))
            ms -= 100

    def run(self, camera, seconds):
        def read():
            if self.clock.t >= 100 + seconds:
                raise EndOfVideo
            return camera(self.clock.t - 100)

        return run_live(self.ctl, read, on_tick=self.tick, clock=self.clock, sleep=self.clock.sleep)

    def mode_at(self, t):
        return [m for s, m in self.modes if s <= t][-1]


@pytest.mark.parametrize("read_s", [0.0333, 0.2, 0.9])
def test_simulated_board_keeps_real_time_whatever_the_frame_rate(read_s):
    rig = Rig()

    def camera(t):
        rig.clock.sleep(read_s)
        return rig.frame()

    rig.run(camera, 60)
    assert rig.board.seq.now == pytest.approx(60_000, abs=1000)
    assert rig.mode_at(59) == "A"


def test_failed_reads_send_the_board_to_fallback_and_recovery_brings_it_back():
    rig = Rig()

    def camera(t):
        rig.clock.sleep(0.1)
        return None if 10 <= t < 25 else rig.frame()

    stats = rig.run(camera, 40)
    assert rig.mode_at(9) == "A" and rig.mode_at(17) == "F" and rig.mode_at(39) == "A"
    assert stats.camera_lost > 0


def test_a_frozen_stream_counts_as_a_lost_camera():
    rig = Rig()
    stuck = np.zeros((4, 4, 3), np.uint8)

    def camera(t):
        rig.clock.sleep(0.1)
        return stuck if t >= 10 else rig.frame()

    stats = rig.run(camera, 30)
    assert rig.mode_at(9) == "A" and rig.mode_at(17) == "F" and rig.mode_at(29) == "F"
    assert stats.frozen > 100


def test_a_blocking_read_sends_nothing_so_the_board_falls_back():
    rig = Rig()

    def camera(t):
        rig.clock.sleep(20 if 10 <= t < 11 else 0.1)
        return rig.frame()

    rig.run(camera, 45)
    assert rig.mode_at(9) == "A" and rig.mode_at(16) == "F" and rig.mode_at(29) == "F" and rig.mode_at(44) == "A"


def test_detection_slower_than_the_frame_age_limit_is_not_steered_on():
    rig = Rig(detect_s=2.5)
    stats = rig.run(lambda t: rig.frame(), 30)
    assert stats.requests == {} and stats.camera_lost > 0


def test_q_still_works_when_the_camera_is_dead():
    rig = Rig()
    shown = []

    def show(frame, ctl):
        shown.append(rig.clock.t)
        return len(shown) < 5

    run_live(rig.ctl, lambda: rig.frame() if rig.n == 0 else None, show, rig.tick, rig.clock, rig.clock.sleep)
    assert len(shown) == 5


@pytest.mark.parametrize("fps", [23.976, 25.0, 30.0, 59.94])
def test_video_and_board_clocks_do_not_drift_apart(fps):
    board = SimulatedBoard(2)
    ctl = Controller(J, lambda f: [], Actuated(), BoardLink(board))
    n = int(600 * fps)
    run_video(ctl, range(n), fps, on_tick=board.advance)
    assert board.seq.now == pytest.approx(n * 1000 / fps, abs=1)


class Clip:
    """The parts of cv2.VideoCapture that PacedClip uses."""

    def __init__(self, n):
        self.n, self.pos, self.reads = n, 0, []

    def grab(self):
        self.pos += 1
        return self.pos <= self.n

    def read(self):
        ok = self.grab()
        self.reads.append(self.pos)
        return ok, np.full((2, 2, 3), self.pos % 251, np.uint8) if ok else None


@pytest.mark.parametrize("detect_s", [0.0, 0.3])
def test_paced_clip_plays_in_real_time(detect_s):
    rig = Rig(detect_s=detect_s)
    clip = Clip(30 * 30)  # 30 s at 30 fps
    run_live(rig.ctl, PacedClip(clip, 30.0, rig.clock, rig.clock.sleep), on_tick=rig.tick, clock=rig.clock, sleep=rig.clock.sleep)
    assert rig.clock.t - 100 == pytest.approx(30, abs=0.5)
    assert rig.mode_at(29) == "A" and all(m == "A" for s, m in rig.modes if s > 2)
    assert (len(clip.reads) > 890) == (detect_s == 0)


def test_one_missed_detection_does_not_end_the_green():
    """A car waits on the green phase and one on the red phase. The detector misses the
    first for a single frame, just when the controller decides."""
    rig = Rig(detect=lambda f: [CAR_1] if rig.n % 10 == 1 else [CAR_0, CAR_1])
    wanted = []
    decide = rig.ctl.policy.decide
    rig.ctl.policy = SimpleNamespace(decide=lambda obs: wanted.append((obs.interval, decide(obs))) or wanted[-1][1])

    def camera(t):
        rig.clock.sleep(0.1)
        return rig.frame()

    rig.run(camera, 40)
    assert len(wanted) > 30 and {w for _, w in wanted} == {0}


def test_status_age_is_added_to_elapsed():
    seen = []
    board = SimulatedBoard(2)
    ctl = Controller(J, lambda f: [], SimpleNamespace(decide=lambda obs: seen.append(obs)), BoardLink(board))
    board.write(protocol.heartbeat(1))
    board.advance(4000)  # phase 0 green for 1 s
    ctl.step(0.0)
    ctl._next_decision = 0.0
    ctl.on_frame(None, 0.9)
    ctl.step(0.9)  # nothing new from the board
    assert seen[-1].elapsed == pytest.approx(ctl.link.last_status.elapsed_ms / 1000 + 0.9)


def test_board_with_more_phases_than_the_config_is_not_steered():
    from trafficpulse.view import draw

    board = SimulatedBoard(4)
    ctl = Controller(J, lambda f: [CAR_0], Actuated(), BoardLink(board))
    frame = np.zeros((36, 64, 3), np.uint8)
    modes = []
    for i in range(3000):  # the board serves its extra phases once they are 120 s overdue
        ctl.on_frame(frame, i * 0.1)
        ctl.step(i * 0.1)
        board.advance(100)
        modes.append(board.seq.mode)
        if i % 50 == 0:
            draw(frame, ctl)
    assert ctl.stats.wrong_board > 0
    # once it is clear, the PC stays silent, also while the board shows phase 0 or 1
    assert modes[1000] == "A" and set(modes[1600:]) == {"F"}


# ------------------------------------------------------------ the command itself


@pytest.fixture
def cli(monkeypatch):
    """`trafficpulse run` with a stub for Ultralytics. Returns a runner."""
    from trafficpulse import vision
    from trafficpulse.cli import app

    monkeypatch.setattr(vision, "YoloDetector", lambda weights: lambda frame: [CAR_0, CAR_1])
    return lambda *args: CliRunner().invoke(app, ["run", "--config", str(ROOT / "config" / "two-way.json"), *args])


@pytest.fixture
def clip(tmp_path):
    cv2 = pytest.importorskip("cv2")
    path = tmp_path / "clip.avi"
    out = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"MJPG"), 10.0, (64, 48))
    assert out.isOpened()
    for i in range(300):
        out.write(np.full((48, 64, 3), i % 251, np.uint8))
    out.release()
    return str(path)


def test_run_command_on_a_clip_with_a_simulated_board(cli, clip):
    r = cli("--source", clip, "--no-show")
    assert r.exit_code == 0, r.output
    assert "frames 300, decisions 29" in r.output  # one per second, less the first (no status yet)
    assert "camera-lost steps 0" in r.output


def test_run_command_plays_a_clip_in_real_time_for_a_board_on_a_port(cli, tmp_path, monkeypatch):
    cv2 = pytest.importorskip("cv2")
    path = tmp_path / "short.avi"
    out = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"MJPG"), 10.0, (64, 48))
    for i in range(30):
        out.write(np.full((48, 64, 3), i * 8, np.uint8))
    out.release()

    class RealTimeBoard(SimulatedBoard):  # runs on the wall clock, as a board on COM5 would
        start = time.monotonic()

        @property
        def in_waiting(self):
            self.advance(int((time.monotonic() - self.start) * 1000) - self.seq.now)
            return super().in_waiting

    boards = []

    def fake_open(device):
        assert device == "COM5"
        boards.append(RealTimeBoard(2))
        boards[0].start = time.monotonic()
        return BoardLink(boards[0])

    monkeypatch.setattr(BoardLink, "open", fake_open)
    t0 = time.monotonic()
    r = cli("--source", str(path), "--port", "COM5", "--no-show")
    assert r.exit_code == 0, r.output
    assert 2.5 < time.monotonic() - t0 < 6
    assert "simulated board" not in r.output
    assert boards[0].last_seq >= 2  # messages reached the board
    assert "decisions 0" not in r.output


def test_run_command_on_a_live_source_with_a_simulated_board(cli, monkeypatch):
    import cv2

    class Camera:
        n = 0

        def __init__(self, source):
            assert source == 0

        def isOpened(self):
            return True

        def get(self, _):
            return 0.0

        def read(self):
            self.n += 1
            if self.n > 40:
                raise KeyboardInterrupt
            return True, np.full((48, 64, 3), self.n, np.uint8)

        def release(self):
            pass

    monkeypatch.setattr(cv2, "VideoCapture", Camera)
    r = cli("--source", "0", "--no-show")
    assert r.exit_code == 0, r.output
    assert "frames 40" in r.output


def test_run_command_reports_a_missing_source(cli):
    r = cli("--source", "no-such-file.mp4", "--no-show")
    assert r.exit_code == 2 and "cannot open video source" in r.output


def test_opening_the_port_does_not_assert_dtr(monkeypatch):
    """Asserting DTR resets a Nano, which would cut the running signal."""
    import serial

    from trafficpulse import link

    events = []

    class Port:
        def __init__(self, device, baud, timeout):
            assert device is None

        def __setattr__(self, k, v):
            events.append((k, v))

        def open(self):
            events.append("open")

    monkeypatch.setattr(serial, "Serial", Port)
    monkeypatch.setattr(link.time, "sleep", lambda s: None)
    BoardLink.open("COM99")
    assert events.index(("dtr", False)) < events.index("open") and events[-1] == "open"
