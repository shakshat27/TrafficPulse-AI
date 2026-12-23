"""The signal sequencer: the safety rules, as they run on the controller board.

This is a line-for-line Python model of firmware/trafficpulse_nano/trafficpulse_nano.ino,
so the simulator and the tests exercise the exact rules the hardware enforces.
`tests/test_firmware_diff.py` runs both on the same input and requires identical behaviour.

The PC never switches lights directly. It only *requests* a phase. The
sequencer decides when a change is allowed:

* a green lasts at least MIN_GREEN before a change can start,
* every change goes green -> yellow (YELLOW) -> all red (ALL_RED) -> new green,
* no green lasts longer than MAX_GREEN while another phase exists, whatever the PC asks,
* no phase stays red longer than MAX_RED: once a phase has waited that long it is
  served next (the board has no detectors, so it may serve an empty phase; that is
  the price of a guarantee that does not depend on the PC),
* if no valid message arrives for HEARTBEAT_TIMEOUT, it runs a fixed-time cycle
  (FIXED_GREEN per phase) until messages come back,
* at power-up it shows all red for STARTUP_ALL_RED, then starts phase 0 in fixed-time mode.

Only one phase is ever green or yellow at a time; every other phase is red.
All times are integer milliseconds, as on the board (which counts modulo 2**32).
"""

from __future__ import annotations

from dataclasses import dataclass

MIN_GREEN_MS = 7_000
MAX_GREEN_MS = 60_000
YELLOW_MS = 3_000
ALL_RED_MS = 2_000
FIXED_GREEN_MS = 25_000
MAX_RED_MS = 120_000
HEARTBEAT_TIMEOUT_MS = 3_000
STARTUP_ALL_RED_MS = 3_000
MAX_PHASES = 4

GREEN, YELLOW, ALL_RED = "G", "Y", "R"
ADAPTIVE, FALLBACK = "A", "F"


@dataclass
class Timing:
    min_green: int = MIN_GREEN_MS
    max_green: int = MAX_GREEN_MS
    yellow: int = YELLOW_MS
    all_red: int = ALL_RED_MS
    fixed_green: int = FIXED_GREEN_MS
    max_red: int = MAX_RED_MS
    heartbeat_timeout: int = HEARTBEAT_TIMEOUT_MS
    startup_all_red: int = STARTUP_ALL_RED_MS

    def __post_init__(self):
        if not (0 < self.min_green <= self.max_green and self.yellow > 0 and self.all_red > 0):
            raise ValueError("timing: need 0 < min_green <= max_green, yellow > 0, all_red > 0")
        if not (self.min_green <= self.fixed_green <= self.max_green):
            raise ValueError("timing: fixed_green must lie between min_green and max_green")
        if self.max_red < self.max_green + self.yellow + self.all_red:
            raise ValueError("timing: max_red must be at least max_green + yellow + all_red")


class Sequencer:
    def __init__(self, num_phases: int, timing: Timing | None = None):
        if not 2 <= num_phases <= MAX_PHASES:
            raise ValueError(f"num_phases must be 2..{MAX_PHASES}")
        self.n = num_phases
        self.t = timing or Timing()
        self.now = 0
        self.phase = 0  # the phase that is green/yellow, or was last green during all-red
        self.interval = ALL_RED
        self.interval_start = 0
        self.target = 0
        self.last_msg = -10**9
        self.requested: int | None = None
        self.starting = True  # power-up all-red
        self.red_since = [0] * num_phases  # when each phase last stopped being green/yellow

    # ------------------------------------------------------------ inputs

    def on_request(self, phase: int) -> bool:
        """A valid request message from the PC (also counts as a heartbeat)."""
        if not 0 <= phase < self.n:
            return False
        self.on_heartbeat()
        self.requested = phase
        return True

    def on_heartbeat(self) -> None:
        if self.mode == FALLBACK:
            self.requested = None  # a request from before the silence is out of date
        self.last_msg = self.now

    # ------------------------------------------------------------ clock

    @property
    def mode(self) -> str:
        # Computed live, as the firmware's adaptive() does, so a status sent
        # right after the first message already reports adaptive mode.
        return ADAPTIVE if self.now - self.last_msg <= self.t.heartbeat_timeout else FALLBACK

    def _overdue(self) -> int | None:
        """The phase that has waited longest, if it has waited MAX_RED or more."""
        others = [p for p in range(self.n) if p != self.phase]
        p = max(others, key=lambda q: self.now - self.red_since[q])
        return p if self.now - self.red_since[p] >= self.t.max_red else None

    def elapsed(self) -> int:
        return self.now - self.interval_start

    def tick(self, dt_ms: int) -> None:
        """Advance time. The board calls this from loop() with the millis() delta."""
        self.now += dt_ms
        e = self.elapsed()

        if self.starting:
            if e >= self.t.startup_all_red:
                self.starting = False
                self._start_green(0)
            return

        if self.interval == GREEN:
            want = self._wanted_phase(e)
            if want != self.phase and e >= self.t.min_green:
                self.target = want
                self.interval, self.interval_start = YELLOW, self.now
        elif self.interval == YELLOW:
            if e >= self.t.yellow:
                self.interval, self.interval_start = ALL_RED, self.now
                self.red_since[self.phase] = self.now
        else:  # ALL_RED
            if e >= self.t.all_red:
                # Re-check at the last moment: a phase may have become overdue
                # while this change was already under way.
                overdue = self._overdue()
                self._start_green(self.target if overdue is None else overdue)

    def _wanted_phase(self, e: int) -> int:
        nxt = (self.phase + 1) % self.n
        overdue = self._overdue()  # fairness backstop
        if overdue is not None:
            return overdue
        if self.mode == FALLBACK:
            return nxt if e >= self.t.fixed_green else self.phase
        want = self.requested if self.requested is not None else self.phase
        if e >= self.t.max_green and want == self.phase:
            return nxt  # hard cap: the PC can't starve the other phases
        return want

    def _start_green(self, phase: int) -> None:
        self.phase = phase
        self.interval, self.interval_start = GREEN, self.now
        if self.requested == phase:
            self.requested = None  # served

    # ------------------------------------------------------------ outputs

    def lamps(self) -> list[str]:
        """Per phase: 'G', 'Y' or 'R'."""
        out = [ALL_RED] * self.n
        if not self.starting and self.interval in (GREEN, YELLOW):
            out[self.phase] = self.interval
        return out

    def status(self) -> dict:
        return {
            "mode": self.mode,
            "phase": self.phase,
            "interval": ALL_RED if self.starting else self.interval,
            "elapsed_ms": self.elapsed(),
        }
