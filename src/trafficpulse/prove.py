"""Exhaustive check of the board's safety rules against every possible controller.

Testing tries some message sequences. This visits *every* state the sequencer can reach when, at each
step, the PC may do anything it can do: stay silent, send a heartbeat, or request any phase. If a rule
held in all of them, no controller can break it, however clever, broken or hostile. If a rule fails,
the shortest message sequence that breaks it is returned.

It runs the same `Sequencer` as everything else, which `tests/test_firmware_diff.py` compares with the
real sketch. Time moves in fixed steps (every limit is a whole number of steps), so the claim is about
messages arriving on that grid, not about every microsecond.
"""

from __future__ import annotations

import json
import shutil
import subprocess
import sys
import tempfile
from dataclasses import dataclass, field
from pathlib import Path
from time import perf_counter

from .sequencer import ALL_RED, GREEN, YELLOW, Sequencer, Timing

SILENT, HEARTBEAT = -2, -1


@dataclass
class Proof:
    phases: int
    step_ms: int
    states: int = 0
    transitions: int = 0
    seconds: float = 0.0
    complete: bool = False
    violation: str | None = None
    attack: list[str] = field(default_factory=list)  # messages that lead to it, one per step
    longest_red_ms: int = 0
    longest_green_ms: int = 0

    @property
    def proven(self) -> bool:
        return self.complete and self.violation is None


def _freeze(s: Sequencer) -> tuple:
    """Everything that decides future behaviour, with times relative to now."""
    silent = min(s.now - s.last_msg, s.t.heartbeat_timeout + 1)
    red = tuple(-1 if s.interval in (GREEN, YELLOW) and p == s.phase and not s.starting else s.now - s.red_since[p]
                for p in range(s.n))
    return (s.phase, s.interval, s.now - s.interval_start, s.target if s.interval != GREEN else 0, silent,
            None if s.mode == "F" else s.requested, s.starting, red)


def _thaw(state: tuple, s: Sequencer) -> None:
    s.now = 10**7
    s.phase, s.interval, e, s.target, silent, s.requested, s.starting, red = state
    s.interval_start = s.now - e
    s.last_msg = s.now - silent
    s.red_since = [s.now - max(r, 0) for r in red]


def _check(before: tuple, lamps0: list[str], s: Sequencer, step: int, bound: int) -> str | None:
    lamps, t = s.lamps(), s.t
    if sum(x != ALL_RED for x in lamps) > 1:
        return f"two phases out of red at once: {lamps}"
    e = before[2] + step  # how long the interval had lasted when it ended
    for p, (a, b) in enumerate(zip(lamps0, lamps)):
        if a == b:
            continue
        if (a, b) not in ((GREEN, YELLOW), (YELLOW, ALL_RED), (ALL_RED, GREEN)):
            return f"phase {p} went {a} -> {b}"
        if a == GREEN and e < t.min_green:
            return f"green on phase {p} lasted only {e} ms"
        if a == YELLOW and e < t.yellow:
            return f"yellow on phase {p} lasted only {e} ms"
        if b == GREEN and e < (t.startup_all_red if before[6] else t.all_red):
            return f"all-red before phase {p} lasted only {e} ms"
    if lamps0 != lamps and GREEN in lamps0 and GREEN in lamps:
        return "green moved without a clearance"
    if s.interval == GREEN and s.elapsed() > t.max_green and not s.starting:
        return f"green on phase {s.phase} ran past {t.max_green} ms"
    worst = max(s.now - s.red_since[p] for p in range(s.n) if lamps[p] == ALL_RED) if s.n else 0
    if worst > bound:
        return f"a phase stayed red for {worst} ms (allowed {bound})"
    return None


def red_bound(n: int, t: Timing, step: int) -> int:
    """Longest possible red: the limit, plus the changes already under way or queued ahead of it."""
    change = t.yellow + t.all_red
    return t.max_red + (n - 1) * (t.min_green + change) + change + n * step


def prove(phases: int, step_ms: int = 1000, timing: Timing | None = None, max_states: int = 3_000_000,
          sequencer=Sequencer) -> Proof:
    t = timing or Timing()
    r = Proof(phases, step_ms)
    limits = (t.min_green, t.max_green, t.yellow, t.all_red, t.fixed_green, t.max_red, t.startup_all_red)
    if any(x % step_ms for x in limits):
        raise ValueError(f"every limit must be a multiple of the {step_ms} ms step")
    s = sequencer(phases, t)
    start = _freeze(s)
    bound = red_bound(phases, t, step_ms)
    came: dict[tuple, tuple[tuple, int] | None] = {start: None}
    frontier = [start]
    began = perf_counter()
    actions = (SILENT, HEARTBEAT, *range(phases))
    while frontier:
        following = []
        for state in frontier:
            for a in actions:
                _thaw(state, s)
                lamps0 = s.lamps()
                if a == HEARTBEAT:
                    s.on_heartbeat()
                elif a >= 0:
                    s.on_request(a)
                s.tick(step_ms)
                r.transitions += 1
                bad = _check(state, lamps0, s, step_ms, bound)
                new = _freeze(s)
                if bad:
                    r.violation, r.states = bad, len(came)
                    r.attack = _path(came, state) + [_say(a)]
                    r.seconds = perf_counter() - began
                    return r
                if new not in came:
                    came[new] = (state, a)
                    following.append(new)
                    r.longest_red_ms = max(r.longest_red_ms, *new[7])
                    if new[1] == GREEN:
                        r.longest_green_ms = max(r.longest_green_ms, new[2])
            if len(came) > max_states:
                r.states, r.seconds = len(came), perf_counter() - began
                return r
        frontier = following
    r.states, r.complete, r.seconds = len(came), True, perf_counter() - began
    return r


def _say(a: int) -> str:
    return {SILENT: "silence", HEARTBEAT: "heartbeat"}.get(a, f"request {a}")


def _path(came: dict, state: tuple) -> list[str]:
    out = []
    while came[state] is not None:
        state, a = came[state]
        out.append(_say(a))
    return out[::-1]


def compiler() -> list[str] | None:
    try:
        import ziglang  # noqa: F401

        return [sys.executable, "-m", "ziglang", "c++"]
    except ImportError:
        return next(([n] for n in ("g++", "clang++") if shutil.which(n)), None)


def prove_sketch(phases: int, step_ms: int = 1000, max_states: int = 5_000_000, firmware: str | Path = "firmware") -> dict:
    """The same check on the real Arduino sketch, compiled for this PC. Returns the checker's report."""
    host = Path(firmware) / "host"
    if not (host / "prove.cpp").exists():
        raise FileNotFoundError(f"{host / 'prove.cpp'} not found; run this from the project folder")
    cxx = compiler()
    if cxx is None:
        raise FileNotFoundError('no C++ compiler; install one with: pip install -e ".[dev]"')
    with tempfile.TemporaryDirectory() as tmp:
        exe = Path(tmp) / "prove.exe"
        subprocess.run(cxx + ["-O2", "-std=gnu++17", f"-DNUM_PHASES={phases}", f"-I{host}", str(host / "prove.cpp"), "-o", str(exe)],
                       check=True, capture_output=True, text=True)
        done = subprocess.run([str(exe), str(step_ms), str(max_states)], capture_output=True, text=True)
    return json.loads(done.stdout)
